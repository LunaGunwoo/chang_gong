#!/usr/bin/env python3
"""Calibrate camera intrinsics from local checkerboard photos.

Pass at least eight distinct, uncropped photos at the resolution used for
inference. Tilt the checkerboard and move it around the frame between photos.
--cols and --rows count inner corners; --square-m is the side of one square.
--layout supplies the measured tank geometry: world_tags, boat, and optional
water_z_m, tank_bounds_xy_m, tag_family, and max_reprojection_error_px fields.
The output JSON contains that layout and the estimated camera intrinsics.

Example:
  python boat_calibrate.py --cols 9 --rows 6 --square-m 0.025 \
      --layout tank-layout.json --output boat-calibration.json photo-*.png
"""

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from boat_vision import Calibration


MIN_VIEWS = 8
MIN_CORNER_SHIFT = 0.015


def collect_views(paths, cols, rows):
    frame_size = None
    views = []
    skipped = []
    for path in paths:
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            skipped.append({"path": str(path), "reason": "unreadable image"})
            continue
        size = (image.shape[1], image.shape[0])
        if frame_size is not None and size != frame_size:
            skipped.append({"path": str(path), "reason": f"resolution differs from {frame_size[0]}x{frame_size[1]}"})
            continue
        found, corners = cv2.findChessboardCornersSB(image, (cols, rows), cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            skipped.append({"path": str(path), "reason": "checkerboard not found"})
            continue
        if is_duplicate(corners, views, size, cols, rows):
            skipped.append({"path": str(path), "reason": "checkerboard view too similar to another photo"})
            continue
        frame_size = size
        views.append((path, corners))
    return frame_size, views, skipped


def is_duplicate(corners, views, frame_size, cols, rows):
    grid = corners.reshape(rows, cols, 2)
    orientations = (0, 1, 2, 3) if cols == rows else (0, 2)
    variants = [np.rot90(grid, turns).reshape(-1, 2) for turns in orientations]
    threshold = MIN_CORNER_SHIFT * math.hypot(*frame_size)
    return any(
        np.sqrt(np.mean(np.sum((variant - previous.reshape(-1, 2)) ** 2, axis=1))) < threshold
        for _, previous in views for variant in variants
    )


def calibrate(frame_size, views, cols, rows, square_m):
    board = np.zeros((rows * cols, 3), dtype=np.float32)
    board[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * square_m
    corners = [points for _, points in views]
    rms, matrix, distortion, rotations, translations = cv2.calibrateCamera(
        [board] * len(views), corners, frame_size, None, None
    )
    per_view = []
    for (path, measured), rotation, translation in zip(views, rotations, translations, strict=True):
        projected, _ = cv2.projectPoints(board, rotation, translation, matrix, distortion)
        corner_errors = np.linalg.norm(measured - projected, axis=2)
        per_view.append({
            "path": str(path),
            "rms_px": float(np.sqrt(np.mean(corner_errors ** 2))),
            "mean_px": float(np.mean(corner_errors)),
        })
    return matrix, distortion, float(rms), per_view


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cols", required=True, type=int, help="horizontal count of inner corners")
    parser.add_argument("--rows", required=True, type=int, help="vertical count of inner corners")
    parser.add_argument("--square-m", required=True, type=float, help="side length of one square in metres")
    parser.add_argument("--layout", required=False, type=Path, default=None, help="JSON with measured tank and AprilTag geometry (optional with --intrinsics-only)")
    parser.add_argument("--intrinsics-only", action="store_true", help="output frame_size_px, camera_matrix, and dist_coeffs only (autoloaded by camera_stream.py)")
    parser.add_argument("--overwrite", action="store_true", help="overwrite output JSON if it already exists")
    parser.add_argument("--output", required=True, type=Path, help="new calibration JSON file")
    parser.add_argument("images", nargs="+", type=Path, help="checkerboard photo paths")
    args = parser.parse_args()

    if min(args.cols, args.rows) < 3:
        parser.error("--cols and --rows must both be at least 3")
    if not math.isfinite(args.square_m) or args.square_m <= 0:
        parser.error("--square-m must be a positive finite length")
    if args.output.exists() and not args.overwrite:
        parser.error(f"output already exists: {args.output}")
    if not args.intrinsics_only and args.layout is None:
        parser.error("--layout is required unless --intrinsics-only is set")

    try:
        layout = None
        if args.layout is not None:
            layout = json.loads(args.layout.read_text(encoding="utf-8"))
            if not isinstance(layout, dict):
                raise ValueError("layout must contain a JSON object")
            if not args.intrinsics_only and ("world_tags" not in layout or "boat" not in layout):
                raise ValueError("layout must provide world_tags and boat")
        frame_size, views, skipped = collect_views(args.images, args.cols, args.rows)
        if len(views) < MIN_VIEWS:
            for skipped_view in skipped:
                print(f"Skipped {skipped_view['path']}: {skipped_view['reason']}", file=sys.stderr)
            raise ValueError(f"need at least {MIN_VIEWS} distinct detected views; found {len(views)}")
        matrix, distortion, rms, per_view = calibrate(frame_size, views, args.cols, args.rows, args.square_m)
        if args.intrinsics_only:
            calibration = {
                "frame_size_px": list(frame_size),
                "camera_matrix": matrix.tolist(),
                "dist_coeffs": distortion.reshape(-1).tolist(),
                "rms_reprojection_px": float(rms),
            }
        else:
            calibration = {
                **(layout or {}),
                "frame_size_px": list(frame_size),
                "camera_matrix": matrix.tolist(),
                "dist_coeffs": distortion.reshape(-1).tolist(),
            }
            Calibration.from_dict(calibration)
        summary = {
            "output": str(args.output),
            "intrinsics_only": bool(args.intrinsics_only),
            "frame_size_px": list(frame_size),
            "rms_reprojection_px": rms,
            "mean_reprojection_px": float(np.mean([view["mean_px"] for view in per_view])),
            "used_views": per_view,
            "skipped_views": skipped,
        }
        summary_json = json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False)
        calibration_json = json.dumps(calibration, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        args.output.parent.mkdir(parents=True, exist_ok=True)
        mode = "w" if args.overwrite else "x"
        handle = args.output.open(mode, encoding="utf-8")
        try:
            with handle:
                handle.write(calibration_json)
        except OSError:
            if not args.overwrite:
                args.output.unlink(missing_ok=True)
            raise
    except (AttributeError, KeyError, OSError, TypeError, ValueError, cv2.error) as exc:
        parser.error(str(exc))
    print(summary_json)


if __name__ == "__main__":
    main()
