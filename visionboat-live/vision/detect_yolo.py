import argparse
import json
from pathlib import Path
from time import perf_counter
from typing import NamedTuple

import cv2 as cv
try:
    import ncnn
except ImportError:
    ncnn = None
import numpy as np


Box = tuple[int, int, int, int]
DEFAULT_MODEL = Path(__file__).resolve().parent / "models" / "rescue_ncnn_model"
CPU_THREADS = 2


class Detection(NamedTuple):
    box: Box
    confidence: float


class YoloDetector:
    """Run the single-class YOLO26 NCNN export on BGR frames."""

    def __init__(self, model: Path = DEFAULT_MODEL, *, confidence: float | None = None, threads: int = CPU_THREADS):
        if ncnn is None:
            raise RuntimeError("ncnn is not installed; run with .venv/bin/python after installing ncnn")
        model = Path(model)
        if threads < 1:
            raise ValueError("The number of NCNN threads must be positive.")
        config_path = model / "config.json"
        if not config_path.is_file():
            raise OSError(f"NCNN model is missing {config_path}")
        config = json.loads(config_path.read_text(encoding="utf-8"))
        self.height, self.width = config["height"], config["width"]
        self.confidence = config["confidence"] if confidence is None else confidence
        if not 0 < self.confidence <= 1:
            raise ValueError("Confidence must be in (0, 1].")

        self.net = ncnn.Net()
        self.net.opt.num_threads = threads
        self.net.opt.use_vulkan_compute = False
        if self.net.load_param(str(model / "model.ncnn.param")) != 0:
            raise OSError(f"Cannot load NCNN parameters in {model}")
        if self.net.load_model(str(model / "model.ncnn.bin")) != 0:
            raise OSError(f"Cannot load NCNN weights in {model}")
        (self.input_name,) = self.net.input_names()
        (self.output_name,) = self.net.output_names()

    def predict(self, frame: np.ndarray, *, confidence: float | None = None) -> Detection | None:
        source_h, source_w = frame.shape[:2]
        scale = min(self.height / source_h, self.width / source_w)
        scaled_w, scaled_h = max(1, round(source_w * scale)), max(1, round(source_h * scale))
        left, top = (self.width - scaled_w) // 2, (self.height - scaled_h) // 2
        image = cv.resize(frame, (scaled_w, scaled_h), interpolation=cv.INTER_LINEAR)
        image = cv.copyMakeBorder(
            image, top, self.height - scaled_h - top, left, self.width - scaled_w - left,
            cv.BORDER_CONSTANT, value=(114, 114, 114),
        )
        rgb = cv.cvtColor(image, cv.COLOR_BGR2RGB)
        chw = np.ascontiguousarray(rgb.transpose(2, 0, 1), dtype=np.float32)
        chw *= 1 / 255

        extractor = self.net.create_extractor()
        if extractor.input(self.input_name, ncnn.Mat(chw)) != 0:
            raise RuntimeError("NCNN rejected the input image.")
        status, result = extractor.extract(self.output_name)
        if status != 0:
            raise RuntimeError(f"NCNN inference failed with status {status}.")
        predictions = np.asarray(result)
        if predictions.ndim != 2 or predictions.shape[0] != 5:
            raise RuntimeError(f"Expected the NCNN one-class (5, anchors) output, got {predictions.shape}.")

        x, y, w, h, scores = predictions
        threshold = self.confidence if confidence is None else confidence
        eligible = np.flatnonzero(
            (scores >= threshold) & np.isfinite(predictions).all(axis=0) & (w > 0) & (h > 0)
            & (x + w / 2 > left) & (x - w / 2 < left + scaled_w)
            & (y + h / 2 > top) & (y - h / 2 < top + scaled_h)
        )
        if not eligible.size:
            return None

        # Returning only the highest-scored valid box makes duplicate suppression unnecessary.
        i = eligible[scores[eligible].argmax()]
        box = (
            max(0, round((float(x[i] - w[i] / 2) - left) * source_w / scaled_w)),
            max(0, round((float(y[i] - h[i] / 2) - top) * source_h / scaled_h)),
            min(source_w, round((float(x[i] + w[i] / 2) - left) * source_w / scaled_w)),
            min(source_h, round((float(y[i] + h[i] / 2) - top) * source_h / scaled_h)),
        )
        if box[0] >= box[2] or box[1] >= box[3]:
            return None
        return Detection(box, float(scores[i]))

    def detect(self, frame: np.ndarray) -> Box | None:
        result = self.predict(frame)
        return result.box if result is not None else None


def open_video_file(source: str):
    cap = cv.VideoCapture(source, cv.CAP_FFMPEG, [cv.CAP_PROP_N_THREADS, CPU_THREADS])
    if cap.isOpened():
        return cap
    cap.release()
    return cv.VideoCapture(source)


def benchmark(detector, source, seconds, camera=False):
    cap = cv.VideoCapture(source) if camera else open_video_file(source)
    samples = []
    try:
        if not cap.isOpened():
            raise OSError(f"Cannot open {source}")
        for _ in range(3):
            ok, frame = cap.read()
            if not ok:
                raise OSError(f"Cannot read {source}")
            detector.detect(frame)

        started = perf_counter()
        while perf_counter() - started < seconds:
            step = perf_counter()
            ok, frame = cap.read()
            if not ok:
                if camera:
                    raise OSError(f"Camera {source} stopped delivering frames")
                break
            detector.detect(frame)
            samples.append(perf_counter() - step)
        elapsed = perf_counter() - started
    finally:
        cap.release()
    if not samples:
        raise ValueError("No benchmark frames after warmup.")
    fps = len(samples) / elapsed
    print(f"{len(samples)} frames, {fps:.1f} fps, read-to-box p95 {1000 * np.percentile(samples, 95):.1f} ms")
    return fps


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Measure camera/video read through NCNN box output.")
    sources = parser.add_mutually_exclusive_group(required=True)
    sources.add_argument("--camera", type=int, help="OpenCV camera index.")
    sources.add_argument("--video", type=Path)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--threads", type=int, default=CPU_THREADS)
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args()
    cv.setNumThreads(2)
    camera = args.camera is not None
    try:
        benchmark(YoloDetector(args.model, threads=args.threads), args.camera if camera else str(args.video),
                  args.seconds, camera)
    except (OSError, ValueError, RuntimeError, cv.error) as error:
        parser.exit(1, f"{error}\n")
