#!/usr/bin/env python3
"""Laptop webcam helper for checkerboard capture and live AprilTag + YOLO preview."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROLE_LABELS = {
    0: "0:BOAT",
    1: "1:EAST(+X)",
    2: "2:WEST(-X)",
    3: "3:SOUTH(-Y)",
    4: "4:NORTH(+Y)",
    20: "20:TARGET",
}


def build_detector(family: str = "DICT_APRILTAG_25h9") -> cv2.aruco.ArucoDetector:
    if not family.startswith("DICT_APRILTAG_") or not hasattr(cv2.aruco, family):
        raise ValueError(f"unknown OpenCV AprilTag family {family!r}")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family))
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary, params)


def annotate_tags(vis: np.ndarray, corners, ids) -> list[int]:
    """Draw detected AprilTag outlines, TL(0) marker, and role labels on a BGR frame."""
    detected_ids: list[int] = []
    if ids is None:
        return detected_ids
    for marker_id, quad in zip(ids.flatten().tolist(), corners):
        detected_ids.append(int(marker_id))
        pts = np.round(quad.reshape(4, 2)).astype(np.int32)
        cv2.polylines(vis, [pts], isClosed=True, color=(0, 220, 80), thickness=2, lineType=cv2.LINE_AA)
        cv2.circle(vis, tuple(pts[0]), 5, (0, 80, 255), -1, lineType=cv2.LINE_AA)
        label = ROLE_LABELS.get(int(marker_id), f"ID:{marker_id}")
        tx, ty = int(pts[0][0]), max(22, int(pts[0][1]) - 8)
        cv2.putText(vis, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 140), 1, cv2.LINE_AA)
    return sorted(detected_ids)


def _draw_hud(vis: np.ndarray, lines: list[str], *, ok: bool = True) -> None:
    color = (40, 230, 100) if ok else (0, 200, 255)
    y = 28
    for line in lines:
        cv2.putText(vis, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(vis, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, color, 2, cv2.LINE_AA)
        y += 28


def _open_camera(index: int, width: int | None, height: int | None) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera index {index}")
    if width is not None:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    if height is not None:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"Opened camera {index} at {actual_w}x{actual_h}", file=sys.stderr, flush=True)
    return cap


def _next_index(directory: Path, prefix: str, suffix: str = ".png") -> int:
    highest = 0
    if directory.exists():
        for path in directory.glob(f"{prefix}_*{suffix}"):
            stem = path.stem[len(prefix) + 1 :]
            if stem.isdigit():
                highest = max(highest, int(stem))
    return highest + 1


def run_capture(args: argparse.Namespace) -> None:
    args.out_dir.mkdir(parents=True, exist_ok=True)
    saved_count = len(list(args.out_dir.glob("calib_*.png")))
    next_idx = _next_index(args.out_dir, "calib")
    cap = _open_camera(args.camera, args.width, args.height)
    window = "VisionBoat Calibration Capture"
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("camera frame unavailable")
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCornersSB(
                gray, (args.cols, args.rows), cv2.CALIB_CB_NORMALIZE_IMAGE
            )
            vis = frame.copy()
            if found:
                cv2.drawChessboardCorners(vis, (args.cols, args.rows), corners, found)
                hud = [
                    f"Chessboard {args.cols}x{args.rows} OK - SPACE/s: save [{saved_count}/8+]",
                    "Tilt & move board across frame | q/ESC: quit",
                ]
            else:
                hud = [
                    f"Looking for {args.cols}x{args.rows} checkerboard [{saved_count}/8+]",
                    "q/ESC: quit",
                ]
            _draw_hud(vis, hud, ok=bool(found))
            cv2.imshow(window, vis)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key in (ord(" "), ord("s")):
                if found or args.allow_any:
                    out_path = args.out_dir / f"calib_{next_idx:03d}.png"
                    if not cv2.imwrite(str(out_path), frame):
                        raise OSError(f"failed to write {out_path}")
                    next_idx += 1
                    saved_count += 1
                    print(f"Saved unannotated calibration photo: {out_path}", flush=True)
                else:
                    print("Checkerboard not detected in current frame; photo not saved.", file=sys.stderr)
    finally:
        cap.release()
        cv2.destroyAllWindows()

    print(
        "\nNext calibration command:\n"
        f"  .venv/bin/python vision/boat_calibrate.py --cols {args.cols} --rows {args.rows} "
        f"--square-m 0.025 --layout vision/layout.local.json --output vision/calibration.local.json "
        f"{args.out_dir}/*.png"
    )


def run_preview(args: argparse.Namespace) -> None:
    detector = build_detector(args.family)
    model = None
    model_label = "AprilTag-only"
    if args.model is not None:
        if not args.model.is_file():
            raise FileNotFoundError(f"model file not found: {args.model}")
        from ultralytics import YOLO

        model = YOLO(str(args.model))
        model_label = f"{args.model.name} ({model.task})"
        print(f"Loaded YOLO model: {model_label} on device={args.device}", file=sys.stderr, flush=True)

    args.save_dir.mkdir(parents=True, exist_ok=True)
    snap_idx = _next_index(args.save_dir, "snap")
    cap = _open_camera(args.camera, args.width, args.height)
    window = "VisionBoat Laptop Preview"
    fps_smooth = 0.0
    try:
        while True:
            t0 = time.monotonic()
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("camera frame unavailable")

            vis = frame.copy()
            if model is not None:
                result = model.predict(
                    frame, imgsz=args.imgsz, conf=args.conf, device=args.device, verbose=False
                )[0]
                vis = result.plot(img=vis)

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detector.detectMarkers(gray)
            detected_ids = annotate_tags(vis, corners, ids)

            dt = max(1e-4, time.monotonic() - t0)
            fps = 1.0 / dt
            fps_smooth = fps if fps_smooth == 0.0 else 0.8 * fps_smooth + 0.2 * fps
            _draw_hud(
                vis,
                [
                    f"{model_label} | {fps_smooth:.1f} FPS | Tags({args.family.replace('DICT_APRILTAG_', '')}): {detected_ids}",
                    "s: save snapshot | q/ESC: quit",
                ],
                ok=True,
            )
            cv2.imshow(window, vis)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s"):
                snap_path = args.save_dir / f"snap_{snap_idx:03d}.png"
                if not cv2.imwrite(str(snap_path), vis):
                    raise OSError(f"failed to write {snap_path}")
                snap_idx += 1
                print(f"Saved snapshot: {snap_path}", flush=True)
    finally:
        cap.release()
        cv2.destroyAllWindows()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    cap_p = subparsers.add_parser("capture", help="capture unannotated checkerboard calibration photos")
    cap_p.add_argument("--camera", type=int, default=0)
    cap_p.add_argument("--cols", type=int, default=9)
    cap_p.add_argument("--rows", type=int, default=6)
    cap_p.add_argument("--out-dir", type=Path, default=Path("vision/calib_photos"))
    cap_p.add_argument("--width", type=int)
    cap_p.add_argument("--height", type=int)
    cap_p.add_argument("--allow-any", action="store_true", help="allow saving even when chessboard is not found")

    prev_p = subparsers.add_parser("preview", help="live laptop webcam preview with AprilTag 25h9 and optional YOLO")
    prev_p.add_argument("--camera", type=int, default=0)
    prev_p.add_argument("--model", type=Path, help="optional YOLO .pt weights (e.g. vision/models/yolo11n.pt)")
    prev_p.add_argument("--conf", type=float, default=0.25)
    prev_p.add_argument("--imgsz", type=int, default=640)
    prev_p.add_argument("--device", default="cpu")
    prev_p.add_argument("--family", default="DICT_APRILTAG_25h9")
    prev_p.add_argument("--width", type=int)
    prev_p.add_argument("--height", type=int)
    prev_p.add_argument("--save-dir", type=Path, default=Path("vision/snapshots"))
    return parser


def main() -> None:
    args = build_parser().parse_args()
    if args.command == "capture":
        run_capture(args)
    elif args.command == "preview":
        run_preview(args)


if __name__ == "__main__":
    main()
