"""Export an existing video into a raw-frame PNG (0.png..N.png) + pink detection JSON session."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2

VISION_DIR = Path(__file__).resolve().parent
ROOT_DIR = VISION_DIR.parent
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

from detect_pink import PinkDetector, draw_box  # noqa: E402
from detect_yolo import YoloDetector  # noqa: E402
from session_recorder import VisionSessionRecorder  # noqa: E402


def export_video_to_session(
    source: Path,
    out_dir: Path | None = None,
    *,
    preview: bool = False,
    write_labels: bool = True,
    max_frames: int | None = None,
    backend: str = "rule",
    confidence: float | None = None,
) -> dict:
    src = Path(source)
    cap = cv2.VideoCapture(str(src))
    if not cap.isOpened():
        raise OSError(f"Cannot open input video {src}")

    recorder: VisionSessionRecorder | None = None
    writer: cv2.VideoWriter | None = None
    try:
        fps = float(cap.get(cv2.CAP_PROP_FPS))
        if not math.isfinite(fps) or fps <= 0.0:
            fps = 30.0
        width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

        if out_dir is not None:
            resolved_out = Path(out_dir).expanduser()
            root_dir = resolved_out.parent
            session_name = resolved_out.name
        else:
            root_dir = ROOT_DIR / "logs" / "vision_sessions"
            session_name = None

        detector_name = "rescue-yolo" if backend == "yolo" else "pink-rule"
        detector = YoloDetector(confidence=confidence) if backend == "yolo" else PinkDetector()
        idx = 0
        while max_frames is None or idx < max_frames:
            ok, frame = cap.read()
            if not ok or frame is None:
                break
            fh, fw = frame.shape[:2]
            if recorder is None:
                recorder = VisionSessionRecorder(
                    root_dir,
                    width=fw or width,
                    height=fh or height,
                    detector=detector_name,
                    source_video=str(src.resolve()),
                    write_labels=write_labels,
                    session_name=session_name,
                )
                if preview:
                    writer = cv2.VideoWriter(
                        str(recorder.session_dir / "preview.mp4"),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        fps,
                        (fw, fh),
                    )
                    if not writer.isOpened():
                        raise OSError("Cannot open preview MP4 writer")

            box = detector.detect(frame)
            water_contact = ((box[0] + box[2]) / 2.0, float(box[3])) if box is not None else None
            recorder.record_frame(
                frame,
                detector=detector_name,
                bbox_xyxy=box,
                water_contact_px=water_contact,
                t_mono_s=idx / fps,
            )
            if writer is not None:
                vis = frame.copy()
                if box is not None:
                    draw_box(vis, box)
                writer.write(vis)
            idx += 1

        if recorder is None:
            raise OSError(f"No video frames decoded from {src}")
        return recorder.stop()
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        if recorder is not None:
            recorder.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Input video file (.mp4, .avi, etc.)")
    parser.add_argument("--out-dir", type=Path, default=None, help="Destination session directory")
    parser.add_argument("--preview", action="store_true", help="Also write overlay preview.mp4 for visual review")
    parser.add_argument("--no-labels", action="store_true", help="Skip generating YOLO labels/*.txt and data.yaml")
    parser.add_argument("--max-frames", type=int, default=None, help="Optional max frame limit")
    parser.add_argument("--backend", choices=("yolo", "rule"), default="yolo", help="Victim detector backend")
    parser.add_argument("--confidence", type=float, default=None, help="Override YOLO confidence threshold")
    args = parser.parse_args()

    try:
        summary = export_video_to_session(
            args.source,
            args.out_dir,
            preview=args.preview,
            write_labels=not args.no_labels,
            max_frames=args.max_frames,
            backend=args.backend,
            confidence=args.confidence,
        )
    except (OSError, ValueError, cv2.error) as exc:
        parser.exit(1, f"{exc}\n")

    print(
        f"Exported {summary['frames_saved']} raw PNGs ({summary['frames_detected']} victim detections) "
        f"to {summary['session_dir']}"
    )


if __name__ == "__main__":
    main()
