"""Fit and apply a small planar similarity correction from measured pool points."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Alignment:
    rotation_deg: float = 0.0
    scale: float = 1.0
    tx_m: float = 0.0
    ty_m: float = 0.0

    @classmethod
    def from_dict(cls, value):
        if value is None:
            return cls()
        if not isinstance(value, dict) or set(value) != {"rotation_deg", "scale", "tx_m", "ty_m"}:
            raise ValueError("xy_alignment requires rotation_deg, scale, tx_m and ty_m")
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in value.values()):
            raise ValueError("xy_alignment values must be finite numbers")
        alignment = cls(**value)
        if not (0.9 <= alignment.scale <= 1.1 and abs(alignment.rotation_deg) <= 25
                and math.hypot(alignment.tx_m, alignment.ty_m) <= 0.3):
            raise ValueError("alignment correction too large; check tag coordinates, units and axis directions")
        return alignment

    def point(self, x, y):
        angle = math.radians(self.rotation_deg)
        c, s = math.cos(angle), math.sin(angle)
        return (self.scale * (c * x - s * y) + self.tx_m,
                self.scale * (s * x + c * y) + self.ty_m)

    def yaw(self, degrees):
        return (degrees + self.rotation_deg + 180) % 360 - 180


def fit(samples, allow_scale=False):
    if not isinstance(samples, list) or len(samples) < 3:
        raise ValueError("provide at least three pairs at non-collinear measured points")
    src = np.asarray([sample["camera_xy_m"] for sample in samples], dtype=float)
    dst = np.asarray([sample["reference_xy_m"] for sample in samples], dtype=float)
    if (src.shape != (len(samples), 2) or dst.shape != src.shape or
            not np.isfinite(src).all() or not np.isfinite(dst).all()):
        raise ValueError("each pair must contain two finite 2D points in metres")
    src_mean, dst_mean = src.mean(axis=0), dst.mean(axis=0)
    centered_src, centered_dst = src - src_mean, dst - dst_mean
    for centered in (centered_src, centered_dst):
        spread = np.linalg.svd(centered, compute_uv=False)
        if spread[1] < 0.025:
            raise ValueError("reference points must span both axes; move samples farther apart")
    dot = float(np.sum(centered_src * centered_dst))
    cross = float(np.sum(centered_src[:, 0] * centered_dst[:, 1] -
                         centered_src[:, 1] * centered_dst[:, 0]))
    if math.hypot(dot, cross) <= 1e-9:
        raise ValueError("camera points do not match reference ordering or axes")
    scale = math.hypot(dot, cross) / float(np.sum(centered_src ** 2)) if allow_scale else 1.0
    rotation = math.degrees(math.atan2(cross, dot))
    linear = Alignment(rotation, scale)
    translated = dst_mean - linear.point(*src_mean)
    params = {"rotation_deg": rotation, "scale": scale,
              "tx_m": float(translated[0]), "ty_m": float(translated[1])}
    alignment = Alignment.from_dict(params)
    corrected = np.asarray([alignment.point(*point) for point in src])
    residuals = np.linalg.norm(corrected - dst, axis=1)
    if float(np.max(residuals)) > 0.10:
        raise ValueError("a fitted point still differs by more than 10 cm; verify measurements")
    return params, {
        "point_count": len(src),
        "before_rms_m": float(np.sqrt(np.mean(np.sum((src - dst) ** 2, axis=1)))),
        "after_rms_m": float(np.sqrt(np.mean(residuals ** 2))),
        "max_error_m": float(np.max(residuals)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=Path, required=True, help="JSON point pairs in metres")
    parser.add_argument("--calibration", type=Path, required=True, help="original camera calibration JSON")
    parser.add_argument("--output", type=Path, required=True, help="new calibration JSON")
    parser.add_argument("--allow-scale", action="store_true", help="fit up to 10%% scale correction")
    args = parser.parse_args()
    try:
        calibration = json.loads(args.calibration.read_text(encoding="utf-8"))
        if not isinstance(calibration, dict) or calibration.get("xy_alignment"):
            raise ValueError("start with the original calibration without an existing xy_alignment")
        pairs = json.loads(args.pairs.read_text(encoding="utf-8"))
        calibration["xy_alignment"], report = fit(pairs, args.allow_scale)
        with args.output.open("x", encoding="utf-8") as f:
            json.dump(calibration, f, indent=2, ensure_ascii=False, allow_nan=False)
            f.write("\n")
        print(json.dumps(report, indent=2, allow_nan=False))
    except (TypeError, KeyError, ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
