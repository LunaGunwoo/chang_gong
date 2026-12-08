import argparse
from collections import namedtuple
from math import isfinite
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import perf_counter

import cv2 as cv
import numpy as np

if __package__:
    from .detect_yolo import CPU_THREADS, DEFAULT_MODEL, Box, YoloDetector, open_video_file
else:
    from detect_yolo import CPU_THREADS, DEFAULT_MODEL, Box, YoloDetector, open_video_file

Component = namedtuple("Component", "left top right bottom pixels")
WORK_WIDTH = 540
MAX_AGE = 18
BOX_COLOR = (80, 245, 95)
CLOSE_KERNEL = cv.getStructuringElement(cv.MORPH_ELLIPSE, (9, 9))


def pink_mask(frame: np.ndarray, compensate_reflection: bool) -> np.ndarray:
    hue, saturation, value = cv.split(cv.cvtColor(frame, cv.COLOR_BGR2HSV))
    pink_hue = (hue >= 150) | (hue <= 2)
    colored = saturation >= 50
    if compensate_reflection:
        green = frame[:, :, 1].astype(np.int16)
        red_excess = frame[:, :, 2].astype(np.int16) - green
        # Mixing in white reduces both red excess and the distance from green to white.
        colored |= (red_excess >= 8) & (5 * red_excess >= 255 - green)
    return (pink_hue & (value >= 40) & colored).astype(np.uint8) * 255


def components_in(mask: np.ndarray) -> list[Component]:
    closed = cv.morphologyEx(mask, cv.MORPH_CLOSE, CLOSE_KERNEL)
    count, labels, stats, _ = cv.connectedComponentsWithStats(closed, connectivity=8)
    pixels = np.bincount(labels[mask != 0], minlength=count)
    components = []
    for label, (x, y, w, h, _) in enumerate(stats[1:], start=1):
        area = int(pixels[label])
        if min(w, h) >= 3 and area >= 12 and area >= 0.1 * w * h:
            components.append(Component(int(x), int(y), int(x + w), int(y + h), area))
    return components


def find_box(
    frame: np.ndarray, previous: Box | None, age: int, compensate_reflection: bool
) -> Box | None:
    components = components_in(pink_mask(frame, compensate_reflection))
    candidates = [component for component in components if component.pixels >= 105]
    if previous is not None:
        left, top, right, bottom = previous
        extent = max(right - left, bottom - top)
        radius = min(
            80 + min(60, 0.55 * extent),
            42 + min(60, 0.42 * extent) + 4 * max(0, age - 2),
        )
        center_x, center_y = (left + right) / 2, (top + bottom) / 2
        candidates = [
            component
            for component in candidates
            if ((component.left + component.right) / 2 - center_x) ** 2
            + ((component.top + component.bottom) / 2 - center_y) ** 2 <= radius**2
        ]

    seed = max(candidates, key=lambda component: component.pixels, default=None)
    if seed is None:
        return None

    extent = max(seed.right - seed.left, seed.bottom - seed.top)
    gap = min(36, max(6, round(0.52 * extent)))
    neighbors = []
    for component in components:
        dx = max(0, seed.left - component.right, component.left - seed.right)
        dy = max(0, seed.top - component.bottom, component.top - seed.bottom)
        if dx * dx + dy * dy <= gap * gap:
            neighbors.append(component)

    left = min(component.left for component in neighbors)
    top = min(component.top for component in neighbors)
    right = max(component.right for component in neighbors)
    bottom = max(component.bottom for component in neighbors)
    pad = max(2, round(0.06 * max(right - left, bottom - top)))
    height, width = frame.shape[:2]
    return max(0, left - pad), max(0, top - pad), min(width, right + pad), min(height, bottom + pad)


class PinkDetector:
    """Detect one visible target per BGR frame, in source-frame coordinates."""

    def __init__(self) -> None:
        self._previous: Box | None = None
        self._age = MAX_AGE

    def detect(self, frame: np.ndarray, *, compensate_reflection: bool = True) -> Box | None:
        height, width = frame.shape[:2]
        work_height = max(1, round(height * WORK_WIDTH / width))
        if width != WORK_WIDTH:
            frame = cv.resize(frame, (WORK_WIDTH, work_height), interpolation=cv.INTER_AREA)

        self._age += 1
        previous = self._previous if self._age <= MAX_AGE else None
        box = find_box(frame, previous, self._age, compensate_reflection)
        if box is None:
            return None

        self._previous, self._age = box, 0
        left, top, right, bottom = box
        return (
            left * width // WORK_WIDTH,
            top * height // work_height,
            (right * width + WORK_WIDTH - 1) // WORK_WIDTH,
            (bottom * height + work_height - 1) // work_height,
        )


def draw_box(frame: np.ndarray, box: Box, color: tuple[int, int, int] = BOX_COLOR, thickness: int = 4) -> None:
    left, top, right, bottom = box
    cv.rectangle(frame, (left, top), (right - 1, bottom - 1), color, thickness)


def annotate_video(source: Path, output: Path, detector: PinkDetector | YoloDetector | None = None) -> None:
    if source.resolve() == output.resolve() or (output.exists() and source.samefile(output)):
        raise ValueError("Choose an output path different from the input video.")
    if detector is None:
        detector = YoloDetector()

    cap = open_video_file(str(source))
    writer = None
    temporary = None
    try:
        if not cap.isOpened():
            raise OSError(f"Cannot open input video {source}")
        fps = cap.get(cv.CAP_PROP_FPS)
        if not isfinite(fps) or fps <= 0:
            raise OSError("The input video has no valid frame rate.")
        expected = round(cap.get(cv.CAP_PROP_FRAME_COUNT))

        with NamedTemporaryFile(dir=output.parent, prefix=f".{output.stem}-", suffix=".mp4", delete=False) as file:
            temporary = Path(file.name)

        decode_time = detection_time = 0.0
        total = detected = 0
        started = perf_counter()
        while True:
            step = perf_counter()
            ok, frame = cap.read()
            decode_time += perf_counter() - step
            if not ok:
                break
            if writer is None:
                h, w = frame.shape[:2]
                writer = cv.VideoWriter(str(temporary), cv.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
                if not writer.isOpened():
                    raise OSError(f"Cannot start MP4 encoder for {output}")

            step = perf_counter()
            box = detector.detect(frame)
            detection_time += perf_counter() - step
            if box is not None:
                draw_box(frame, box)
                detected += 1
            writer.write(frame)
            total += 1
            if total % 1000 == 0:
                print(f"Processed {total}/{expected or '?'} frames", flush=True)

        if total == 0 or (expected > 0 and total != expected):
            raise OSError(f"Decoded {total} frames, expected {expected}.")
        writer.release()
        writer = None

        check = cv.VideoCapture(str(temporary))
        try:
            if not check.isOpened() or round(check.get(cv.CAP_PROP_FRAME_COUNT)) != total:
                raise OSError("Encoded video could not be reopened with the expected frame count.")
        finally:
            check.release()
        temporary.replace(output)
        elapsed = perf_counter() - started
        print(f"Wrote {total} frames to {output} with {detected} boxes.")
        print(f"Detection {total / detection_time:.1f} fps, decode + detection "
              f"{total / (decode_time + detection_time):.1f} fps, full export {total / elapsed:.1f} fps")
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Annotate the visible pink rescue target in a video.")
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path, help="Destination for the annotated MP4.")
    parser.add_argument("--backend", choices=("yolo", "rule"), default="yolo")
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--confidence", type=float, help="Override the model's confidence threshold.")
    parser.add_argument("--threads", type=int, default=CPU_THREADS, help="NCNN CPU threads.")
    args = parser.parse_args()
    output = args.output or args.source.with_name(f"{args.source.stem}_{args.backend}_detected.mp4")
    if output.suffix.lower() != ".mp4":
        parser.error("The output path must end in .mp4.")
    cv.setNumThreads(2)
    try:
        detector = (YoloDetector(args.model, confidence=args.confidence, threads=args.threads)
                    if args.backend == "yolo" else PinkDetector())
        annotate_video(args.source, output, detector)
    except (OSError, ValueError, RuntimeError, cv.error) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
