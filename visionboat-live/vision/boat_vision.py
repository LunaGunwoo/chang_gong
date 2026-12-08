#!/usr/bin/env python3
"""Find a battery and boat in a webcam frame and locate them in tank coordinates.

Calibration JSON uses these keys:
  frame_size_px: [width, height] of the calibrated, uncropped frames.
  camera_matrix: OpenCV 3x3 intrinsic matrix for that frame size.
  dist_coeffs: OpenCV pinhole distortion coefficients. Use [] for zero distortion.
  world_tags: {"<id>": [[X, Y, Z], ...]} with four measured corners per fixed tag.
  boat: {"id": <tag ID>, "tag_size_m": <black-square side in metres>,
         "forward_yaw_deg": <angle CCW from tag +X, default 0>,
         "reference_offset_m": [dx, dy, dz] in tag coordinates, default [0, 0, 0]}.
  water_z_m: Z of the horizontal water surface, default 0.
  tank_bounds_xy_m: optional [xmin, ymin, xmax, ymax] in metres. Reject goals
                    whose mask contact projects outside these bounds.
  tag_family: OpenCV AprilTag family, default DICT_APRILTAG_25h9.
  max_reprojection_error_px: maximum RMS corner error in pixels, default 4.

World is right-handed with +Z up. Each marker's corner order is its decoded
top-left, top-right, bottom-right, bottom-left, independent of camera rotation.
Tag axes point printed right (+X), printed up (+Y), and out of the print (+Z).
Angles in the output are CCW from world +X, in [-180, 180) degrees.
"""

import argparse
import json
import math
import sys
import time
from contextlib import redirect_stdout
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

try:
    from .pose_graph import (
        FrozenStaticMap,
        ServoKinematics,
        check_frozen_map_distance_consistency,
        measure_covisible_pairs,
        solve_layout_free_multitag_frame,
    )
except ImportError:
    from pose_graph import (
        FrozenStaticMap,
        ServoKinematics,
        check_frozen_map_distance_consistency,
        measure_covisible_pairs,
        solve_layout_free_multitag_frame,
    )


def _array(value, shape, label):
    array = np.asarray(value, dtype=np.float64)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"{label} must have shape {shape} and finite values")
    return array


@dataclass(frozen=True)
class Calibration:
    frame_size_px: tuple[int, int]
    camera_matrix: np.ndarray
    dist_coeffs: np.ndarray
    world_tags: dict[int, np.ndarray]
    boat_id: int
    boat_tag_size_m: float
    boat_forward_yaw_deg: float
    boat_reference_offset_m: np.ndarray
    water_z_m: float
    tag_family: str
    max_reprojection_error_px: float
    tank_bounds_xy_m: tuple[float, float, float, float] | None = None

    @classmethod
    def from_dict(cls, data):
        dimensions = _array(data["frame_size_px"], (2,), "frame_size_px")
        if (dimensions < 1).any() or (dimensions != np.floor(dimensions)).any():
            raise ValueError("frame_size_px must contain positive integers")
        width, height = map(int, dimensions)
        matrix = _array(data["camera_matrix"], (3, 3), "camera_matrix")
        if matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or not np.allclose(matrix[2], [0, 0, 1]):
            raise ValueError("camera_matrix needs positive focal lengths and last row [0, 0, 1]")
        coeffs = np.asarray(data["dist_coeffs"], dtype=np.float64).reshape(-1)
        if coeffs.size not in (0, 4, 5, 8, 12, 14) or not np.isfinite(coeffs).all():
            raise ValueError("dist_coeffs must contain 0, 4, 5, 8, 12 or 14 finite values")

        tags = {
            int(marker_id): _array(corners, (4, 3), f"world_tags[{marker_id}]")
            for marker_id, corners in data["world_tags"].items()
        }
        if not tags or any(np.linalg.matrix_rank(corners - corners.mean(axis=0)) < 2
                           for corners in tags.values()):
            raise ValueError("world_tags requires at least one tag with noncollinear corners")

        boat = data["boat"]
        boat_id = int(boat["id"])
        boat_size = float(boat["tag_size_m"])
        yaw_offset = float(boat.get("forward_yaw_deg", 0))
        reference_offset = _array(boat.get("reference_offset_m", [0, 0, 0]),
                                  (3,), "boat.reference_offset_m")
        water_z = float(data.get("water_z_m", 0))
        max_error = float(data.get("max_reprojection_error_px", 4))
        if not np.isfinite([boat_size, yaw_offset, water_z, max_error]).all():
            raise ValueError("boat dimensions, heading, water level and reprojection limit must be finite")
        if boat_size <= 0 or max_error <= 0:
            raise ValueError("tag_size_m and max_reprojection_error_px must be positive")

        bounds = None
        if data.get("tank_bounds_xy_m") is not None:
            xmin, ymin, xmax, ymax = map(float, _array(data["tank_bounds_xy_m"], (4,), "tank_bounds_xy_m"))
            if xmin >= xmax or ymin >= ymax:
                raise ValueError("tank_bounds_xy_m must be [xmin, ymin, xmax, ymax] with increasing limits")
            bounds = xmin, ymin, xmax, ymax

        family = data.get("tag_family", "DICT_APRILTAG_25h9")
        if not family.startswith("DICT_APRILTAG_") or not hasattr(cv2.aruco, family):
            raise ValueError(f"unknown OpenCV AprilTag family {family!r}")
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family))
        if boat_id in tags or any(not 0 <= marker_id < len(dictionary.bytesList)
                                  for marker_id in [boat_id, *tags]):
            raise ValueError("fixed and boat tag IDs must be distinct and valid for the tag family")
        return cls((width, height), matrix, coeffs, tags, boat_id, boat_size,
                   yaw_offset, reference_offset, water_z, family, max_error, bounds)


def default_cardinal_calibration(
    frame_size_px=(640, 480),
    *,
    anchor_radius_m=0.5203,
    bottom_z_m=-0.21,
    fixed_tag_size_m=0.145,
    boat_tag_size_m=0.08,
    hfov_deg=65.0,
):
    """Default 1.20m pool layout with E(1)/W(2)/S(3)/N(4) floor AprilTags 25h9."""
    w, h = int(frame_size_px[0]), int(frame_size_px[1])
    fx = (w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    k = [[fx, 0.0, w / 2.0], [0.0, fx, h / 2.0], [0.0, 0.0, 1.0]]
    half = fixed_tag_size_m / 2.0

    def corners(cx, cy):
        return [
            [cx - half, cy + half, bottom_z_m],
            [cx + half, cy + half, bottom_z_m],
            [cx + half, cy - half, bottom_z_m],
            [cx - half, cy - half, bottom_z_m],
        ]

    return Calibration.from_dict({
        "frame_size_px": [w, h],
        "camera_matrix": k,
        "dist_coeffs": [],
        "tag_family": "DICT_APRILTAG_25h9",
        "world_tags": {
            "1": corners(anchor_radius_m, 0.0),
            "2": corners(-anchor_radius_m, 0.0),
            "3": corners(0.0, -anchor_radius_m),
            "4": corners(0.0, anchor_radius_m),
        },
        "boat": {
            "id": 0,
            "tag_size_m": boat_tag_size_m,
            "forward_yaw_deg": 0.0,
            "reference_offset_m": [0.0, 0.0, 0.0],
        },
        "water_z_m": 0.0,
        "tank_bounds_xy_m": [-0.68, -0.68, 0.68, 0.68],
        "max_reprojection_error_px": 15.0,
    })


def scale_calibration(calibration: Calibration, frame_size_px: tuple[int, int]) -> Calibration:
    """Scale intrinsic camera matrix when capture resolution differs from calibrated size."""
    target_w, target_h = int(frame_size_px[0]), int(frame_size_px[1])
    cal_w, cal_h = calibration.frame_size_px
    if (target_w, target_h) == (cal_w, cal_h):
        return calibration
    mat = calibration.camera_matrix.copy()
    if (target_w < target_h) != (cal_w < cal_h):
        sx = target_w / cal_h
        sy = target_h / cal_w
        fx_orig, fy_orig = float(mat[0, 0]), float(mat[1, 1])
        cx_orig, cy_orig = float(mat[0, 2]), float(mat[1, 2])
        mat[0, 0] = fy_orig * sx
        mat[1, 1] = fx_orig * sy
        mat[0, 2] = target_w * (cy_orig / cal_h)
        mat[1, 2] = target_h * (cx_orig / cal_w)
    else:
        sx = target_w / cal_w
        sy = target_h / cal_h
        mat[0, 0] *= sx
        mat[0, 2] *= sx
        mat[1, 1] *= sy
        mat[1, 2] *= sy
    return Calibration(
        (target_w, target_h),
        mat,
        calibration.dist_coeffs,
        calibration.world_tags,
        calibration.boat_id,
        calibration.boat_tag_size_m,
        calibration.boat_forward_yaw_deg,
        calibration.boat_reference_offset_m,
        calibration.water_z_m,
        calibration.tag_family,
        calibration.max_reprojection_error_px,
        calibration.tank_bounds_xy_m,
    )


def _extract_camera_pose(world_from_camera: np.ndarray, camera_center: np.ndarray) -> dict[str, float]:
    fwd = world_from_camera[:, 2]
    horiz = math.hypot(float(fwd[0]), float(fwd[1]))
    tilt_deg = math.degrees(math.asin(max(-1.0, min(1.0, float(fwd[2])))))
    if horiz >= 1e-3:
        pan_deg = math.degrees(math.atan2(float(fwd[1]), float(fwd[0])))
    else:
        up = -world_from_camera[:, 1]
        pan_deg = math.degrees(math.atan2(float(up[1]), float(up[0])))
    pan_deg = (pan_deg + 180.0) % 360.0 - 180.0
    return {
        "x_m": round(float(camera_center[0]), 4),
        "y_m": round(float(camera_center[1]), 4),
        "z_m": round(float(camera_center[2]), 4),
        "pan_deg": round(pan_deg, 2),
        "tilt_deg": round(tilt_deg, 2),
    }


def _rot_corners_z(corners: np.ndarray, rad: float) -> np.ndarray:
    """Rotate 4 (x, y, z) corners in-plane around their centroid by rad."""
    center = corners.mean(axis=0)
    ca, sa = math.cos(rad), math.sin(rad)
    rz = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return (corners - center) @ rz.T + center


def _is_horizontal_square(corners: np.ndarray) -> bool:
    """Return True when corners form a nearly horizontal square suitable for IPPE_SQUARE."""
    if corners.shape != (4, 3) or not np.isfinite(corners).all():
        return False
    if float(np.max(corners[:, 2]) - np.min(corners[:, 2])) > 1e-3:
        return False
    sides = [float(np.linalg.norm(corners[(i + 1) % 4] - corners[i])) for i in range(4)]
    mean_side = sum(sides) / 4.0
    if mean_side <= 1e-6:
        return False
    return all(abs(side - mean_side) <= 0.02 * mean_side for side in sides)


@dataclass(frozen=True)
class _LocatedBoat:
    world_from_camera: np.ndarray
    camera_center: np.ndarray
    x_m: float
    y_m: float
    yaw_deg: float


class BoatVision:
    def __init__(self, calibration, *, recalibrate_interval_s: float = 0.0, static_mount: bool = True):
        self._initial_calibration = calibration
        self.calibration = calibration
        self.recalibrate_interval_s = max(0.0, float(recalibrate_interval_s))
        self.static_mount = bool(static_mount)
        half = calibration.boat_tag_size_m / 2
        self.boat_corners = np.array([[-half, half, 0], [half, half, 0],
                                      [half, -half, 0], [-half, -half, 0]])
        yaw = math.radians(calibration.boat_forward_yaw_deg)
        self.boat_forward = np.array([math.cos(yaw), math.sin(yaw), 0])
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, calibration.tag_family))
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)
        self._cached_camera = None
        self._fixed_mount_center: np.ndarray | None = None
        self._mount_samples: list[np.ndarray] = []
        self._learned_world_tags: dict[int, np.ndarray] = {}
        self._last_calibrated_at: float | None = None
        self._last_anchor_ids: list[int] = []
        self._last_visible_anchors: list[int] = []
        self._last_rms_px: float | None = None
        self.calibration_count = 0
        self._calibration_locked: bool = False
        self._locked_base_camera: tuple[np.ndarray, np.ndarray] | None = None
        self._locked_base_servo: tuple[float, float] | None = None
        self._map_frozen: bool = False
        self._servo_kinematics: ServoKinematics | None = None
        self._last_update_mode: str = "none"
        self._frozen_rms_px: float | None = None

    def apply_frozen_map(self, frozen_map: FrozenStaticMap) -> None:
        """Lock fixed tank tags, camera mount center, and servo kinematics from StaticMapBuilder."""
        cal = self.calibration
        frozen_tags = {int(tid): pts.copy() for tid, pts in frozen_map.world_tags.items()}
        self.calibration = Calibration(
            cal.frame_size_px,
            cal.camera_matrix,
            cal.dist_coeffs,
            frozen_tags,
            cal.boat_id,
            cal.boat_tag_size_m,
            cal.boat_forward_yaw_deg,
            cal.boat_reference_offset_m,
            cal.water_z_m,
            cal.tag_family,
            cal.max_reprojection_error_px,
            cal.tank_bounds_xy_m,
        )
        self._map_frozen = True
        self._fixed_mount_center = frozen_map.mount_center.copy()
        self._mount_samples = [frozen_map.mount_center.copy()]
        self._learned_world_tags = {int(tid): pts.copy() for tid, pts in frozen_tags.items()}
        self._servo_kinematics = frozen_map.servo_kinematics
        self._frozen_rms_px = float(frozen_map.rms_px)
        self._last_rms_px = float(frozen_map.rms_px)
        self._last_anchor_ids = sorted(frozen_tags.keys())
        self._last_calibrated_at = time.monotonic()
        if self._servo_kinematics is not None:
            base_wfc = self._servo_kinematics.base_wfc.copy()
            self._cached_camera = (base_wfc, self._fixed_mount_center.copy())
            self._last_update_mode = "servo_kinematics"
        self.calibration_count += 1

    def unfreeze_map(self) -> None:
        """Unlock static map so online multi-tag calibration can run again."""
        self._map_frozen = False
        self._servo_kinematics = None
        self._frozen_rms_px = None
        self._last_update_mode = "none"
        self._fixed_mount_center = None
        self._mount_samples.clear()
        self._learned_world_tags.clear()
        self._cached_camera = None
        self._last_anchor_ids = []
        self._last_rms_px = None
        self.calibration = self._initial_calibration

    def _fixed_tag_size_m(self) -> float:
        for corners in self._initial_calibration.world_tags.values():
            side = float(np.linalg.norm(corners[1] - corners[0]))
            if math.isfinite(side) and side > 0.01:
                return side
        return 0.08

    def _floor_z_m(self) -> float:
        zs = [float(corners[:, 2].mean()) for corners in self._initial_calibration.world_tags.values()]
        return float(sum(zs) / len(zs)) if zs else -0.21

    def set_calibration_locked(
        self,
        locked: bool,
        *,
        servo_pan_deg: float | None = None,
        servo_tilt_deg: float | None = None,
    ) -> bool:
        self._calibration_locked = bool(locked)
        if self._calibration_locked:
            if self._cached_camera is not None:
                world_from_camera, camera_center = self._cached_camera
                self._locked_base_camera = (world_from_camera.copy(), camera_center.copy())
            else:
                self._locked_base_camera = None
            if servo_pan_deg is not None and servo_tilt_deg is not None:
                self._locked_base_servo = (float(servo_pan_deg), float(servo_tilt_deg))
            else:
                self._locked_base_servo = None
        else:
            self._locked_base_camera = None
            self._locked_base_servo = None
        return self._calibration_locked

    def update_locked_servo_angles(self, pan_deg: float, tilt_deg: float) -> None:
        """Rotate locked camera orientation around a fixed mount position using live servo deltas."""
        if self._map_frozen and self._servo_kinematics is not None and self._fixed_mount_center is not None:
            wfc = self._servo_kinematics.predict_wfc(pan_deg, tilt_deg)
            self._cached_camera = (wfc, self._fixed_mount_center.copy())
            return
        if not self._calibration_locked:
            return
        if self._locked_base_camera is None:
            if self._cached_camera is None:
                return
            world_from_camera, camera_center = self._cached_camera
            self._locked_base_camera = (world_from_camera.copy(), camera_center.copy())
        if self._locked_base_servo is None:
            self._locked_base_servo = (float(pan_deg), float(tilt_deg))
            return
        base_pan, base_tilt = self._locked_base_servo
        dp = math.radians(float(pan_deg) - base_pan)
        dt = math.radians(float(tilt_deg) - base_tilt)
        r_pan, _ = cv2.Rodrigues(np.array([0.0, dp, 0.0], dtype=np.float64))
        r_tilt, _ = cv2.Rodrigues(np.array([-dt, 0.0, 0.0], dtype=np.float64))
        base_wfc, base_center = self._locked_base_camera
        self._cached_camera = (base_wfc @ r_pan @ r_tilt, base_center.copy())

    def detect_tags(self, frame):
        if (
            not isinstance(frame, np.ndarray) or frame.ndim != 3
            or frame.shape[2] != 3 or frame.dtype != np.uint8
        ):
            raise ValueError("frame must be a uint8 BGR image with three channels")
        height, width = frame.shape[:2]
        if (width, height) != self.calibration.frame_size_px:
            raise ValueError(f"frame is {width}x{height}, calibration is for "
                             f"{self.calibration.frame_size_px[0]}x{self.calibration.frame_size_px[1]}")
        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        tags = {}
        seen = set()
        if ids is not None:
            for marker_id, observed in zip(ids.flatten(), corners):
                if marker_id in seen:
                    tags.pop(marker_id, None)
                    continue
                seen.add(marker_id)
                tags[int(marker_id)] = observed.reshape(4, 2)
        return tags

    def _poses_with_rms(self, points, pixels):
        """Yield (rotation, translation, rms_px) within the corner reprojection limit."""
        if not np.isfinite(pixels).all() or np.linalg.matrix_rank(pixels - pixels.mean(axis=0)) < 2:
            return
        cal = self.calibration
        try:
            _, rotations, translations, _ = cv2.solvePnPGeneric(
                points, pixels, cal.camera_matrix, cal.dist_coeffs, flags=cv2.SOLVEPNP_SQPNP
            )
        except cv2.error:
            return

        for rvec, tvec in zip(rotations, translations):
            rotation, _ = cv2.Rodrigues(rvec)
            translation = tvec.reshape(3)
            if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
                continue
            if ((points @ rotation.T + translation)[:, 2] <= 0).any():
                continue
            projected, _ = cv2.projectPoints(points, rvec, tvec, cal.camera_matrix, cal.dist_coeffs)
            residuals = projected.reshape(-1, 2) - pixels
            rms = float(np.sqrt(np.mean(np.sum(residuals ** 2, axis=1))))
            if rms <= cal.max_reprojection_error_px:
                yield rotation, translation, rms

    def _poses(self, points, pixels):
        """Yield finite, front-facing solutions within the corner reprojection limit."""
        for rotation, translation, _rms in self._poses_with_rms(points, pixels):
            yield rotation, translation

    def _single_tag_candidates(self, tag_id: int, obs_px: np.ndarray) -> list[tuple[np.ndarray, np.ndarray, float]]:
        cal = self.calibration
        world_pts = cal.world_tags[tag_id]
        candidates: list[tuple[np.ndarray, np.ndarray, float]] = []
        if _is_horizontal_square(world_pts):
            world_center = world_pts.mean(axis=0)
            local_pts = world_pts - world_center
            try:
                _, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                    local_pts, obs_px, cal.camera_matrix, cal.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
            except cv2.error:
                rvecs, tvecs = (), ()
            for rvec, tvec in zip(rvecs, tvecs):
                rotation, _ = cv2.Rodrigues(rvec)
                translation = tvec.reshape(3)
                if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
                    continue
                if ((local_pts @ rotation.T + translation)[:, 2] <= 0).any():
                    continue
                camera_center = world_center - rotation.T @ translation
                if camera_center[2] <= cal.water_z_m:
                    continue
                t_world = -rotation @ camera_center
                projected, _ = cv2.projectPoints(world_pts, rvec, t_world, cal.camera_matrix, cal.dist_coeffs)
                residuals = projected.reshape(-1, 2) - obs_px
                rms = float(np.sqrt(np.mean(np.sum(residuals ** 2, axis=1))))
                if rms <= cal.max_reprojection_error_px:
                    candidates.append((rotation.T, camera_center, rms))
            if candidates:
                return candidates

        for rotation, translation, rms in self._poses_with_rms(world_pts, obs_px):
            camera_center = -rotation.T @ translation
            if camera_center[2] > cal.water_z_m:
                candidates.append((rotation.T, camera_center, rms))
        return candidates

    def _solve_orientation_invariant_camera(
        self, tag_corners: dict[int, np.ndarray], ids: list[int]
    ) -> tuple[np.ndarray, np.ndarray, float] | None:
        """Recover multi-tag camera extrinsics invariant to arbitrary in-plane floor-tag rotations."""
        if len(ids) < 2:
            return None
        cal = self.calibration
        centers = {tid: cal.world_tags[tid].mean(axis=0) for tid in ids}
        zs = [float(c[2]) for c in centers.values()]
        if max(zs) - min(zs) > 0.05:
            return None
        z_floor = sum(zs) / len(zs)

        obs_map: dict[int, np.ndarray] = {}
        ray_map: dict[int, np.ndarray] = {}
        center_ray_map: dict[int, np.ndarray] = {}
        try:
            for tid in ids:
                px4 = _array(tag_corners[tid], (4, 2), f"visible tag {tid}")
                obs_map[tid] = px4
                undist_corners = cv2.undistortPoints(
                    px4.reshape(-1, 1, 2), cal.camera_matrix, cal.dist_coeffs
                ).reshape(4, 2)
                ray_map[tid] = np.column_stack((undist_corners, np.ones(4, dtype=np.float64)))
                center_px = px4.mean(axis=0).reshape(1, 1, 2)
                undist_center = cv2.undistortPoints(
                    center_px, cal.camera_matrix, cal.dist_coeffs
                ).reshape(2)
                center_ray_map[tid] = np.array([undist_center[0], undist_center[1], 1.0], dtype=np.float64)
        except (TypeError, ValueError, cv2.error):
            return None

        best: tuple[float, np.ndarray, np.ndarray] | None = None
        for anchor in ids:
            world_pts = cal.world_tags[anchor]
            if not _is_horizontal_square(world_pts):
                continue
            w_center = centers[anchor]
            local_pts = world_pts - w_center
            try:
                _, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                    local_pts, obs_map[anchor], cal.camera_matrix, cal.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
            except cv2.error:
                continue

            for rvec, tvec in zip(rvecs, tvecs):
                r_c_t, _ = cv2.Rodrigues(rvec)
                t_c_t = tvec.reshape(3)
                if not np.isfinite(r_c_t).all() or not np.isfinite(t_c_t).all():
                    continue
                if ((local_pts @ r_c_t.T + t_c_t)[:, 2] <= 0).any():
                    continue
                r_t_c = r_c_t.T
                c_t = -r_t_c @ t_c_t
                if c_t[2] <= 0:
                    continue

                q_vecs: list[np.ndarray] = []
                w_vecs: list[np.ndarray] = []
                valid_centers = True
                for other in ids:
                    if other == anchor:
                        continue
                    ray_t = r_t_c @ center_ray_map[other]
                    if ray_t[2] >= -1e-4:
                        valid_centers = False
                        break
                    s = -c_t[2] / ray_t[2]
                    p_t = c_t + s * ray_t
                    q_vecs.append(p_t[:2])
                    w_vecs.append((centers[other] - w_center)[:2])
                if not valid_centers or not q_vecs:
                    continue

                sin_sum = sum(float(q[0] * w[1] - q[1] * w[0]) for q, w in zip(q_vecs, w_vecs))
                cos_sum = sum(float(q[0] * w[0] + q[1] * w[1]) for q, w in zip(q_vecs, w_vecs))
                if math.hypot(sin_sum, cos_sum) < 1e-6:
                    continue
                alpha = math.atan2(sin_sum, cos_sum)
                ca, sa = math.cos(alpha), math.sin(alpha)
                rz = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
                r_w_c = rz @ r_t_c
                c_w = w_center + rz @ c_t
                if c_w[2] <= cal.water_z_m:
                    continue

                aligned_pts: list[np.ndarray] = []
                aligned_pxs: list[np.ndarray] = []
                ok_all = True
                for tid in ids:
                    rays_w = ray_map[tid] @ r_w_c.T
                    if (rays_w[:, 2] >= -1e-4).any():
                        ok_all = False
                        break
                    scales = (z_floor - c_w[2]) / rays_w[:, 2]
                    w4_proj = c_w + rays_w * scales[:, None]
                    obs_x = 0.5 * ((w4_proj[1] - w4_proj[0]) + (w4_proj[2] - w4_proj[3]))
                    ref = cal.world_tags[tid]
                    ref_x = 0.5 * ((ref[1] - ref[0]) + (ref[2] - ref[3]))
                    if math.hypot(float(obs_x[0]), float(obs_x[1])) < 1e-6:
                        ok_all = False
                        break
                    theta = math.atan2(float(obs_x[1]), float(obs_x[0])) - math.atan2(float(ref_x[1]), float(ref_x[0]))
                    aligned_pts.append(_rot_corners_z(ref, theta))
                    aligned_pxs.append(obs_map[tid])
                if not ok_all:
                    continue

                pts_all = np.vstack(aligned_pts)
                pxs_all = np.vstack(aligned_pxs)
                learned_map = {tid: pts.copy() for tid, pts in zip(ids, aligned_pts)}
                for rotation, translation, rms in self._poses_with_rms(pts_all, pxs_all):
                    camera_center = -rotation.T @ translation
                    if camera_center[2] > cal.water_z_m:
                        if best is None or rms < best[0]:
                            best = (rms, rotation.T, camera_center, learned_map)

        if best is None:
            return None
        return best[1], best[2], best[0], best[3]

    @staticmethod
    def _rotation_angle_deg(wfc_a: np.ndarray, wfc_b: np.ndarray) -> float:
        tr = float(np.trace(wfc_a.T @ wfc_b))
        return math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr - 1.0)))))

    def _solve_rotation_fixed_center(
        self, camera_center: np.ndarray, world_pts: np.ndarray, obs_px: np.ndarray
    ) -> tuple[np.ndarray, float] | None:
        """Solve 3-DOF pure rotation around a fixed camera center via Wahba/Kabsch SVD."""
        cal = self.calibration
        if not np.isfinite(obs_px).all() or len(world_pts) < 3 or len(world_pts) != len(obs_px):
            return None
        diff = world_pts - camera_center
        norms = np.linalg.norm(diff, axis=1, keepdims=True)
        if (norms < 1e-6).any():
            return None
        w_unit = diff / norms
        try:
            undist = cv2.undistortPoints(
                obs_px.reshape(-1, 1, 2), cal.camera_matrix, cal.dist_coeffs
            ).reshape(-1, 2)
        except cv2.error:
            return None
        c_rays = np.column_stack((undist, np.ones(len(undist), dtype=np.float64)))
        c_unit = c_rays / np.linalg.norm(c_rays, axis=1, keepdims=True)
        u_mat, _, vt_mat = np.linalg.svd(w_unit.T @ c_unit)
        d_sign = 1.0 if float(np.linalg.det(u_mat @ vt_mat)) >= 0.0 else -1.0
        world_from_camera = u_mat @ np.diag([1.0, 1.0, d_sign]) @ vt_mat
        if not np.isfinite(world_from_camera).all():
            return None
        if ((world_pts - camera_center) @ world_from_camera[:, 2] <= 0.0).any():
            return None
        rot = world_from_camera.T
        trans = -rot @ camera_center
        rvec, _ = cv2.Rodrigues(rot)
        projected, _ = cv2.projectPoints(world_pts, rvec, trans, cal.camera_matrix, cal.dist_coeffs)
        residuals = projected.reshape(-1, 2) - obs_px
        rms = float(np.sqrt(np.mean(np.sum(residuals ** 2, axis=1))))
        if rms > cal.max_reprojection_error_px:
            return None
        return world_from_camera, rms

    def _solve_single_tag_rotation_fixed_center(
        self, camera_center: np.ndarray, tag_id: int, obs_px: np.ndarray
    ) -> tuple[np.ndarray, float, np.ndarray] | None:
        """Estimate pure camera rotation from one tag at a fixed mount, searching tag yaw if unlearned."""
        if tag_id in self._learned_world_tags:
            pts = self._learned_world_tags[tag_id]
            res = self._solve_rotation_fixed_center(camera_center, pts, obs_px)
            return (res[0], res[1], pts) if res is not None else None
        ref = self.calibration.world_tags[tag_id]
        best_coarse: tuple[float, int, np.ndarray, np.ndarray] | None = None
        for deg in range(0, 360, 15):
            pts = _rot_corners_z(ref, math.radians(deg))
            res = self._solve_rotation_fixed_center(camera_center, pts, obs_px)
            if res is not None and (best_coarse is None or res[1] < best_coarse[0]):
                best_coarse = (res[1], deg, res[0], pts)
        if best_coarse is None:
            return None
        best = (best_coarse[0], best_coarse[2], best_coarse[3])
        center_deg = best_coarse[1]
        for deg in range(center_deg - 14, center_deg + 15):
            pts = _rot_corners_z(ref, math.radians(deg))
            res = self._solve_rotation_fixed_center(camera_center, pts, obs_px)
            if res is not None and res[1] < best[0]:
                best = (res[1], res[0], pts)
        return best[1], best[0], best[2]

    def _best_multitag_solution(
        self, tag_corners: dict[int, np.ndarray], ids: list[int]
    ) -> tuple[np.ndarray, np.ndarray, float, dict[int, np.ndarray], str] | None:
        cal = self.calibration
        pixels = np.vstack([_array(tag_corners[tag], (4, 2), f"visible tag {tag}") for tag in ids])
        points = np.vstack([cal.world_tags[tag] for tag in ids])
        exact_learned = {tag: cal.world_tags[tag].copy() for tag in ids}
        fixed_candidates: list[tuple[np.ndarray, np.ndarray, float, dict[int, np.ndarray]]] = []
        for rotation, translation, rms in self._poses_with_rms(points, pixels):
            center = -rotation.T @ translation
            if center[2] > cal.water_z_m:
                fixed_candidates.append((rotation.T, center, rms, exact_learned))
        inv = self._solve_orientation_invariant_camera(tag_corners, ids)
        if inv is not None:
            fixed_candidates.append(inv)
        fixed_cand = min(fixed_candidates, key=lambda cand: cand[2]) if fixed_candidates else None

        tank_r = 0.60
        if cal.tank_bounds_xy_m is not None:
            tank_r = max(0.30, min(abs(cal.tank_bounds_xy_m[2]), abs(cal.tank_bounds_xy_m[0])))
        dist_res = solve_layout_free_multitag_frame(
            cal.camera_matrix,
            cal.dist_coeffs,
            tag_corners,
            ids,
            fixed_tag_size_m=self._fixed_tag_size_m(),
            floor_z_m=self._floor_z_m(),
            water_z_m=cal.water_z_m,
            tank_radius_m=tank_r,
            max_reprojection_error_px=cal.max_reprojection_error_px,
            existing_learned_tags=self._learned_world_tags or None,
        )
        if dist_res is not None:
            wfc_d, center_d, rms_d, learned_d, pairs_d = dist_res
            cal_ok, _, _ = check_frozen_map_distance_consistency(cal.world_tags, pairs_d, tol_m=0.04)
            if not cal_ok or fixed_cand is None or (rms_d + 1.5 < fixed_cand[2]):
                return wfc_d, center_d, rms_d, learned_d, "multitag_distance"
        if fixed_cand is not None:
            return fixed_cand[0], fixed_cand[1], fixed_cand[2], fixed_cand[3], "multitag"
        return None

    def calibration_status(self, *, now_s: float | None = None) -> dict:
        now = time.monotonic() if now_s is None else now_s
        age_s = None if self._last_calibrated_at is None else round(max(0.0, now - self._last_calibrated_at), 2)
        cam_xyz = None
        camera_pose = None
        if self._cached_camera is not None:
            cam_xyz = [round(float(v), 3) for v in self._cached_camera[1]]
            camera_pose = _extract_camera_pose(self._cached_camera[0], self._cached_camera[1])
        visible = list(self._last_visible_anchors)
        missing = sorted(self.calibration.world_tags.keys() - set(visible))
        if self._cached_camera is None:
            placement_status = "error"
        elif self._calibration_locked or len(visible) >= 3:
            placement_status = "ok"
        else:
            placement_status = "partial"
        learned_anchor_xy = {
            str(tid): [round(float(pts[:, 0].mean()), 4), round(float(pts[:, 1].mean()), 4)]
            for tid, pts in sorted(self._learned_world_tags.items())
        }
        return {
            "calibrated": self._cached_camera is not None,
            "locked": self._calibration_locked,
            "map_frozen": self._map_frozen,
            "update_mode": self._last_update_mode,
            "servo_model_ready": self._servo_kinematics is not None,
            "servo_model_rms_deg": self._servo_kinematics.rms_deg if self._servo_kinematics is not None else None,
            "frozen_rms_px": round(self._frozen_rms_px, 2) if self._frozen_rms_px is not None else None,
            "mount_fixed": self._fixed_mount_center is not None,
            "learned_anchors": sorted(self._learned_world_tags.keys()),
            "learned_anchor_xy": learned_anchor_xy,
            "anchor_tags": list(self._last_anchor_ids),
            "anchor_count": len(self._last_anchor_ids),
            "visible_anchor_tags": visible,
            "missing_anchor_tags": missing,
            "placement_status": placement_status,
            "reproj_px": round(self._last_rms_px, 2) if self._last_rms_px is not None else None,
            "age_s": age_s,
            "interval_s": self.recalibrate_interval_s,
            "count": self.calibration_count,
            "cam_xyz": cam_xyz,
            "camera_pose": camera_pose,
        }

    def calibrate_camera(
        self,
        tag_corners,
        *,
        now_s: float | None = None,
        force: bool = False,
        refresh_rotation: bool = False,
        servo_pan_deg: float | None = None,
        servo_tilt_deg: float | None = None,
    ):
        """Calibrate camera extrinsics while keeping static mount position fixed once multi-tag anchored."""
        now = time.monotonic() if now_s is None else now_s
        cal = self.calibration
        ids = sorted(cal.world_tags.keys() & tag_corners.keys())
        self._last_visible_anchors = ids
        if force:
            if self._map_frozen:
                self.unfreeze_map()
                cal = self.calibration
                ids = sorted(cal.world_tags.keys() & tag_corners.keys())
                self._last_visible_anchors = ids
            self._fixed_mount_center = None
            self._mount_samples.clear()
            self._learned_world_tags.clear()

        if self._map_frozen and self._fixed_mount_center is not None and not force:
            frozen_ids = sorted(self._learned_world_tags.keys() & tag_corners.keys())
            if frozen_ids:
                try:
                    pixels = np.vstack(
                        [_array(tag_corners[tag], (4, 2), f"visible tag {tag}") for tag in frozen_ids]
                    )
                    points = np.vstack([self._learned_world_tags[tag] for tag in frozen_ids])
                    rot_res = self._solve_rotation_fixed_center(self._fixed_mount_center, points, pixels)
                except (TypeError, ValueError):
                    rot_res = None
                if rot_res is not None:
                    wfc_f, rms_f = rot_res
                    max_rot_rms = min(12.0, float(cal.max_reprojection_error_px))
                    if float(wfc_f[2, 1]) < 0.25 and rms_f <= max_rot_rms:
                        self._cached_camera = (wfc_f, self._fixed_mount_center.copy())
                        self._last_calibrated_at = now
                        self._last_anchor_ids = frozen_ids
                        self._last_rms_px = rms_f
                        self.calibration_count += 1
                        self._last_update_mode = "anchor_svd"
                        return self._cached_camera
            if (
                self._servo_kinematics is not None
                and servo_pan_deg is not None
                and servo_tilt_deg is not None
            ):
                wfc_k = self._servo_kinematics.predict_wfc(servo_pan_deg, servo_tilt_deg)
                self._cached_camera = (wfc_k, self._fixed_mount_center.copy())
                self._last_calibrated_at = now
                self._last_anchor_ids = []
                self._last_rms_px = None
                self._last_update_mode = "servo_kinematics"
                return self._cached_camera
            self._last_update_mode = "stale"
            return self._cached_camera

        if self._calibration_locked and self._cached_camera is not None and not force:
            self._last_update_mode = "locked"
            return self._cached_camera
        due = (
            force
            or refresh_rotation
            or self._cached_camera is None
            or self._last_calibrated_at is None
            or self.recalibrate_interval_s <= 0.0
            or (now - self._last_calibrated_at) >= self.recalibrate_interval_s
            or len(ids) > len(self._last_anchor_ids)
        )
        if ids and due:
            chosen: tuple[np.ndarray, np.ndarray, float] | None = None
            update_mode = "none"
            try:
                if self.static_mount and self._fixed_mount_center is not None:
                    if len(ids) >= 2:
                        reanchored = False
                        relocated_learned = False
                        if len(self._learned_world_tags) >= 2:
                            _, live_pairs = measure_covisible_pairs(
                                cal.camera_matrix,
                                cal.dist_coeffs,
                                tag_corners,
                                self._fixed_tag_size_m(),
                                ids=ids,
                            )
                            learned_ok, _, _ = check_frozen_map_distance_consistency(
                                self._learned_world_tags, live_pairs, tol_m=0.055
                            )
                            relocated_learned = not learned_ok
                        if relocated_learned or len(self._mount_samples) < 5 or any(tid not in self._learned_world_tags for tid in ids):
                            mt = self._best_multitag_solution(tag_corners, ids)
                            if mt is not None:
                                wfc_m, center_m, rms_m, learned_m, mode_m = mt
                                if relocated_learned and mode_m == "multitag_distance" and rms_m <= 6.0:
                                    self._fixed_mount_center = center_m.copy()
                                    self._mount_samples = [center_m.copy()]
                                    self._learned_world_tags = {tid: lpts.copy() for tid, lpts in learned_m.items()}
                                    chosen = (wfc_m, center_m.copy(), rms_m)
                                    update_mode = mode_m
                                    reanchored = True
                                elif rms_m <= 6.0 and float(np.linalg.norm(center_m - self._fixed_mount_center)) <= 0.25:
                                    if len(self._mount_samples) < 5:
                                        self._mount_samples.append(center_m.copy())
                                        self._fixed_mount_center = np.median(np.vstack(self._mount_samples), axis=0)
                                    for tid, lpts in learned_m.items():
                                        if tid not in self._learned_world_tags or rms_m <= 3.5:
                                            self._learned_world_tags[tid] = lpts.copy()
                        if not reanchored:
                            pixels = np.vstack([_array(tag_corners[tag], (4, 2), f"visible tag {tag}") for tag in ids])
                            points = np.vstack([self._learned_world_tags.get(tag, cal.world_tags[tag]) for tag in ids])
                            rot_res = self._solve_rotation_fixed_center(self._fixed_mount_center, points, pixels)
                            if rot_res is not None:
                                chosen = (rot_res[0], self._fixed_mount_center.copy(), rot_res[1])
                                update_mode = "anchor_svd"
                    else:
                        obs_px = _array(tag_corners[ids[0]], (4, 2), f"visible tag {ids[0]}")
                        rot1 = self._solve_single_tag_rotation_fixed_center(self._fixed_mount_center, ids[0], obs_px)
                        if rot1 is not None:
                            wfc1, rms1, pts1 = rot1
                            # Camera stays roughly upright (world -Y_cam points upward: wfc[2, 1] < 0.25)
                            ok_upright = float(wfc1[2, 1]) < 0.25
                            max_rot_rms = min(12.0, float(cal.max_reprojection_error_px))
                            if ok_upright and rms1 <= max_rot_rms:
                                if ids[0] not in self._learned_world_tags and rms1 <= min(8.0, max_rot_rms):
                                    self._learned_world_tags[ids[0]] = pts1.copy()
                                chosen = (wfc1, self._fixed_mount_center.copy(), rms1)
                                update_mode = "anchor_svd"
                else:
                    if len(ids) == 1:
                        obs_px = _array(tag_corners[ids[0]], (4, 2), f"visible tag {ids[0]}")
                        candidates = self._single_tag_candidates(ids[0], obs_px)
                        if candidates:
                            if len(candidates) > 1 and self._cached_camera is not None:
                                prev_center = self._cached_camera[1]
                                chosen = min(
                                    candidates,
                                    key=lambda cand: (float(np.linalg.norm(cand[1] - prev_center)), cand[2]),
                                )
                            else:
                                chosen = min(candidates, key=lambda cand: cand[2])
                            update_mode = "single_tag"
                    else:
                        mt = self._best_multitag_solution(tag_corners, ids)
                        if mt is not None:
                            wfc_m, center_m, rms_m, learned_m, mode_m = mt
                            if self.static_mount:
                                self._fixed_mount_center = center_m.copy()
                                self._mount_samples = [center_m.copy()]
                                self._learned_world_tags.update({tid: pts.copy() for tid, pts in learned_m.items()})
                            chosen = (wfc_m, center_m.copy(), rms_m)
                            update_mode = mode_m
            except (TypeError, ValueError):
                chosen = None

            if chosen is not None:
                world_from_camera, camera_center, rms = chosen
                self._cached_camera = (world_from_camera, camera_center)
                self._last_calibrated_at = now
                self._last_anchor_ids = ids
                self._last_rms_px = rms
                self._last_update_mode = update_mode
                self.calibration_count += 1
                if self._calibration_locked:
                    self._locked_base_camera = (world_from_camera.copy(), camera_center.copy())
                    self._locked_base_servo = None
                return self._cached_camera
            self._last_update_mode = "stale"
        return self._cached_camera

    def estimate(self, tag_corners, target_pixel_xy):
        """Return the control loop's five vision fields, or None if a pose or ray is unavailable."""
        if target_pixel_xy is None:
            return None
        boat = self._locate_boat(tag_corners)
        return None if boat is None else self._estimate_target(boat, target_pixel_xy)

    def locate_camera(self, tag_corners):
        if self.recalibrate_interval_s > 0:
            return self.calibrate_camera(tag_corners)
        cal = self.calibration
        ids = sorted(cal.world_tags.keys() & tag_corners.keys())
        if not ids:
            return None
        try:
            pixels = np.vstack([_array(tag_corners[tag], (4, 2), f"visible tag {tag}") for tag in ids])
        except (TypeError, ValueError):
            return None
        points = np.vstack([cal.world_tags[tag] for tag in ids])
        for rotation, translation in self._poses(points, pixels):
            camera_center = -rotation.T @ translation
            if camera_center[2] > cal.water_z_m:
                return rotation.T, camera_center
        return None

    def estimate_frame(
        self,
        tag_corners,
        target_pixel_xy=None,
        *,
        now_s: float | None = None,
        force_recalibrate: bool = False,
        refresh_rotation: bool = False,
        servo_pan_deg: float | None = None,
        servo_tilt_deg: float | None = None,
    ):
        """Periodically calibrate from E/W/S/N tags and return boat + target poses independently."""
        now = time.monotonic() if now_s is None else now_s
        prev_count = self.calibration_count
        camera = self.calibrate_camera(
            tag_corners,
            now_s=now,
            force=force_recalibrate,
            refresh_rotation=refresh_rotation,
            servo_pan_deg=servo_pan_deg,
            servo_tilt_deg=servo_tilt_deg,
        )
        boat_payload = None
        target_payload = None
        if camera is not None:
            boat = self._locate_boat(tag_corners, camera=camera)
            if boat is not None:
                boat_payload = {
                    "x_m": round(boat.x_m, 4),
                    "y_m": round(boat.y_m, 4),
                    "yaw_deg": round(boat.yaw_deg, 2),
                }
            if target_pixel_xy is not None:
                xy = self.project_to_plane(camera, target_pixel_xy, self.calibration.water_z_m)
                if xy is not None:
                    target_payload = {"x_m": round(xy[0], 4), "y_m": round(xy[1], 4)}
        return {
            "calibration": self.calibration_status(now_s=now),
            "pose_fresh": bool(
                self.calibration_count != prev_count or self._last_update_mode == "servo_kinematics"
            ),
            "boat": boat_payload,
            "target": target_payload,
        }

    def _locate_boat(self, tag_corners, *, camera=None):
        cal = self.calibration
        if cal.boat_id not in tag_corners:
            return None
        try:
            boat_pixels = _array(tag_corners[cal.boat_id], (4, 2), "visible boat tag")
        except (TypeError, ValueError):
            return None
        if camera is None:
            camera = self.locate_camera(tag_corners)
        if camera is None:
            return None
        world_from_camera, camera_center = camera

        for tag_rotation, tag_translation in self._poses(self.boat_corners, boat_pixels):
            tag_in_world = world_from_camera @ tag_rotation
            if tag_in_world[2, 2] > 0:
                break
        else:
            return None
        boat_world = camera_center + world_from_camera @ tag_translation
        boat_world += tag_in_world @ cal.boat_reference_offset_m
        heading = tag_in_world @ self.boat_forward
        if not np.isfinite(boat_world).all() or np.linalg.norm(heading[:2]) < 1e-6:
            return None
        bx, by = float(boat_world[0]), float(boat_world[1])
        if cal.tank_bounds_xy_m is not None:
            xmin, ymin, xmax, ymax = cal.tank_bounds_xy_m
            bound_r = max(0.30, min(abs(xmin), abs(ymin), abs(xmax), abs(ymax)))
            pool_r = 0.60 if 0.60 <= bound_r <= 0.72 else bound_r
            clamp_r = max(0.10, pool_r - 0.02)
            reject_r = pool_r + 0.30
            r_boat = math.hypot(bx, by)
            if r_boat > reject_r:
                return None
            if r_boat > pool_r and r_boat > 1e-12:
                scale = clamp_r / r_boat
                bx *= scale
                by *= scale
        yaw = math.degrees(math.atan2(heading[1], heading[0]))
        return _LocatedBoat(world_from_camera, camera_center, bx, by, (yaw + 180) % 360 - 180)

    def _estimate_target(self, boat, target_pixel_xy):
        xy = self.project_to_plane((boat.world_from_camera, boat.camera_center), target_pixel_xy,
                                   self.calibration.water_z_m)
        if xy is None:
            return None
        return {
            "boat_x_m": boat.x_m,
            "boat_y_m": boat.y_m,
            "boat_yaw_deg": boat.yaw_deg,
            "target_x_m": xy[0],
            "target_y_m": xy[1],
        }

    def project_to_plane(self, camera, pixel, z_m):
        cal = self.calibration
        world_from_camera, camera_center = camera
        if camera_center[2] <= z_m:
            return None
        try:
            target = _array(pixel, (2,), "target pixel")
        except (TypeError, ValueError):
            return None
        if (target < 0).any() or (target >= cal.frame_size_px).any():
            return None

        normalized = cv2.undistortPoints(target.reshape(1, 1, 2), cal.camera_matrix, cal.dist_coeffs)
        ray = world_from_camera @ np.array([*normalized.reshape(2), 1])
        if ray[2] >= -1e-3 * np.linalg.norm(ray):
            return None
        water_hit = camera_center + ((z_m - camera_center[2]) / ray[2]) * ray
        if not np.isfinite(water_hit).all():
            return None
        x_m, y_m = map(float, water_hit[:2])
        if cal.tank_bounds_xy_m is not None:
            xmin, ymin, xmax, ymax = cal.tank_bounds_xy_m
            if not (xmin <= x_m <= xmax and ymin <= y_m <= ymax):
                return None
        return x_m, y_m


@dataclass(frozen=True)
class _BatteryCandidate:
    center_px: tuple[float, float]
    contact_px: tuple[float, float]
    confidence: float


def _battery_candidates(result, tag_corners):
    if result.masks is None or result.boxes is None or not len(result.boxes):
        return
    tag_regions = [np.asarray(corners, dtype=np.float32) for corners in tag_corners]
    confidences = result.boxes.conf.tolist()
    ranked_indices = sorted(range(len(confidences)), key=confidences.__getitem__, reverse=True)
    polygons = result.masks.xy
    height, width = result.orig_shape
    for index in ranked_indices:
        polygon = polygons[index]
        confidence = confidences[index]
        if len(polygon) < 3 or not np.isfinite(polygon).all() or not math.isfinite(confidence):
            continue
        polygon = np.clip(polygon, [0, 0], [width - 1, height - 1])
        center = (polygon.min(axis=0) + polygon.max(axis=0)) / 2
        if any(cv2.pointPolygonTest(region, tuple(center), False) >= 0 for region in tag_regions):
            continue
        bottom = float(polygon[:, 1].max())
        band = polygon[polygon[:, 1] >= bottom - 2]
        yield _BatteryCandidate(tuple(map(float, center)), (float(np.median(band[:, 0])), bottom), confidence)


def battery_contact(result, tag_corners=()):
    """Use the bottom of the highest-confidence mask whose center is outside decoded tags."""
    candidate = next(_battery_candidates(result, tag_corners), None)
    return None if candidate is None else candidate.contact_px


@dataclass(frozen=True)
class FrameEstimate:
    tags: dict[int, np.ndarray]
    target_center_px: tuple[float, float] | None
    target_contact_px: tuple[float, float] | None
    target_confidence: float | None
    pose: dict[str, float] | None


class BatteryVision:
    """Reuse the model and geometric calibration across consecutive BGR frames."""

    def __init__(self, geometry: BoatVision, model_path: str | Path, *, device="cpu",
                 imgsz=1280, confidence=0.25, target_class="battery"):
        model_path = Path(model_path)
        if not model_path.is_file():
            raise ValueError(f"model must point to an existing local file: {model_path}")
        if type(imgsz) is not int or imgsz < 1 or not 0 <= confidence <= 1:
            raise ValueError("imgsz must be a positive integer and confidence must be between 0 and 1")
        self.geometry = geometry
        self.device = device
        self.imgsz = imgsz
        self.confidence = confidence
        with redirect_stdout(sys.stderr):
            from ultralytics import YOLO

            self.model = YOLO(str(model_path))
        if self.model.task != "segment":
            raise ValueError(f"expected segmentation weights, got {self.model.task!r}")
        self.classes = [index for index, name in self.model.names.items()
                        if name.casefold() == target_class.casefold()]
        if not self.classes:
            raise ValueError(f"class {target_class!r} is absent from {model_path}")

    def process(self, frame: np.ndarray, *, require_references=False) -> FrameEstimate:
        """Return the mask's image center and contact, plus the pose when references allow it."""
        tags = self.geometry.detect_tags(frame)
        cal = self.geometry.calibration
        has_references = cal.boat_id in tags and bool(cal.world_tags.keys() & tags.keys())
        if require_references and not has_references:
            return FrameEstimate(tags, None, None, None, None)

        with redirect_stdout(sys.stderr):
            result = self.model.predict(frame, imgsz=self.imgsz, conf=self.confidence,
                                        classes=self.classes, device=self.device, verbose=False)[0]
        candidates = _battery_candidates(result, tags.values())
        candidate = next(candidates, None)
        if candidate is None:
            return FrameEstimate(tags, None, None, None, None)

        boat = self.geometry._locate_boat(tags) if has_references else None
        pose = self.geometry._estimate_target(boat, candidate.contact_px) if boat is not None else None
        if boat is not None and cal.tank_bounds_xy_m is not None and pose is None:
            for candidate in candidates:
                pose = self.geometry._estimate_target(boat, candidate.contact_px)
                if pose is not None:
                    break
            else:
                return FrameEstimate(tags, None, None, None, None)
        return FrameEstimate(tags, candidate.center_px, candidate.contact_px, candidate.confidence, pose)


def recorded_frames(path, max_frames):
    """Yield index, time in ms, frame, with indices and times relative to the source."""
    if path.suffix.casefold() in {".jpg", ".jpeg", ".png", ".webp", ".bmp", ".tiff", ".tif"}:
        frame = cv2.imread(str(path))
        if frame is None:
            raise ValueError(f"could not read image {path}")
        yield 0, 0, frame
        return

    capture = cv2.VideoCapture(str(path))
    try:
        if not capture.isOpened():
            raise ValueError(f"could not open video {path}")
        fps = capture.get(cv2.CAP_PROP_FPS)
        index = 0
        previous = -1.0
        while max_frames is None or index < max_frames:
            success, frame = capture.read()
            if not success:
                if index == 0:
                    raise ValueError(f"could not read the first frame of {path}")
                break
            timestamp = capture.get(cv2.CAP_PROP_POS_MSEC)
            if not math.isfinite(timestamp) or timestamp < 0 or timestamp <= previous:
                if not math.isfinite(fps) or fps <= 0:
                    raise ValueError(f"video {path} has no usable timestamp or frame rate")
                timestamp = 0 if index == 0 else previous + 1000 / fps
            yield index, round(timestamp), frame
            previous = timestamp
            index += 1
    finally:
        capture.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--input", type=Path, required=True, help="local video or image file")
    parser.add_argument("--calibration", type=Path, required=True, help="calibration JSON file")
    parser.add_argument("--model", type=Path, required=True, help="local Ultralytics segmentation weights")
    parser.add_argument("--target-class", default="battery", help="class name in the weights (default: battery)")
    parser.add_argument("--device", default="cpu", help="Ultralytics inference device (default: cpu)")
    parser.add_argument("--confidence", type=float, default=0.25, help="YOLO threshold (default: 0.25)")
    parser.add_argument("--imgsz", type=int, default=1280, help="YOLO inference size (default: 1280)")
    parser.add_argument("--max-frames", type=int, help="read at most this many frames")
    args = parser.parse_args()
    for option, path in (("--input", args.input), ("--calibration", args.calibration), ("--model", args.model)):
        if not path.is_file():
            parser.error(f"{option} must point to an existing local file: {path}")
    if not 0 <= args.confidence <= 1:
        parser.error("--confidence must be between 0 and 1")
    if args.imgsz < 1 or (args.max_frames is not None and args.max_frames < 1):
        parser.error("--imgsz and --max-frames must be positive")

    try:
        with args.calibration.open(encoding="utf-8") as calibration_file:
            vision = BoatVision(Calibration.from_dict(json.load(calibration_file)))
    except (AttributeError, KeyError, TypeError, ValueError, OSError) as exc:
        parser.error(f"invalid calibration {args.calibration}: {exc}")

    try:
        battery = BatteryVision(vision, args.model, device=args.device, imgsz=args.imgsz,
                                confidence=args.confidence, target_class=args.target_class)
        for index, timestamp, frame in recorded_frames(args.input, args.max_frames):
            estimate = battery.process(frame, require_references=True)
            sample = {"frame_index": index, "video_t_ms": timestamp, "vision": estimate.pose}
            print(json.dumps(sample, allow_nan=False), flush=True)
    except (ValueError, cv2.error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
