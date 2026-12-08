"""Pure-NumPy AprilTag Pose-Graph SLAM, fixed-mount bundle adjustment, and servo kinematics."""

from __future__ import annotations

import json
import math
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np


def _wrap_rad(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def _circular_median_rad(angles: list[float]) -> float:
    if len(angles) == 1:
        return _wrap_rad(angles[0])
    sin_m = float(np.median([math.sin(a) for a in angles]))
    cos_m = float(np.median([math.cos(a) for a in angles]))
    if math.hypot(sin_m, cos_m) < 1e-8:
        return _wrap_rad(angles[0])
    return math.atan2(sin_m, cos_m)


def _rot_z(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _so3_project(mat: np.ndarray) -> np.ndarray:
    u, _, vt = np.linalg.svd(mat)
    d = 1.0 if float(np.linalg.det(u @ vt)) >= 0.0 else -1.0
    return u @ np.diag([1.0, 1.0, d]) @ vt


def tag_corners_from_pose(
    cx: float,
    cy: float,
    yaw_rad: float,
    size_m: float,
    floor_z_m: float,
) -> np.ndarray:
    """Return [TL, TR, BR, BL] world (4, 3) corners for a flat horizontal tag."""
    half = size_m * 0.5
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    ux = np.array([c, s, 0.0], dtype=np.float64)
    uy = np.array([-s, c, 0.0], dtype=np.float64)
    center = np.array([cx, cy, floor_z_m], dtype=np.float64)
    return np.vstack(
        [
            center - half * ux + half * uy,  # TL
            center + half * ux + half * uy,  # TR
            center + half * ux - half * uy,  # BR
            center - half * ux - half * uy,  # BL
        ]
    )


def wahba_rotation(
    camera_center: np.ndarray,
    world_pts: np.ndarray,
    c_unit_rays: np.ndarray,
) -> np.ndarray | None:
    """Closed-form 3-DOF camera orientation (world_from_camera) around a fixed camera_center."""
    diff = world_pts - camera_center
    norms = np.linalg.norm(diff, axis=1, keepdims=True)
    if (norms < 1e-6).any():
        return None
    w_unit = diff / norms
    u_mat, _, vt_mat = np.linalg.svd(w_unit.T @ c_unit_rays)
    d_sign = 1.0 if float(np.linalg.det(u_mat @ vt_mat)) >= 0.0 else -1.0
    wfc = u_mat @ np.diag([1.0, 1.0, d_sign]) @ vt_mat
    if not np.isfinite(wfc).all():
        return None
    if (diff @ wfc[:, 2] <= 0.0).any():
        return None
    return wfc


@dataclass(frozen=True)
class ScanFrame:
    pan_deg: float
    tilt_deg: float
    tag_corners: dict[int, np.ndarray]
    target_px: tuple[float, float] | None = None
    timestamp_s: float = 0.0


@dataclass(frozen=True)
class PairMeasurement:
    tag_i: int
    tag_j: int
    dx: float
    dy: float
    dyaw: float
    dist_m: float
    ct_i: np.ndarray
    ct_j: np.ndarray
    score: float


def compute_map_pair_distances(world_tags: dict[int, np.ndarray]) -> dict[str, float]:
    """Return pairwise 2D center distances (m) keyed as 'i-j' for i < j."""
    tids = sorted(world_tags.keys())
    centers = {tid: np.asarray(world_tags[tid], dtype=np.float64).mean(axis=0)[:2] for tid in tids}
    out: dict[str, float] = {}
    for ia in range(len(tids)):
        for ib in range(ia + 1, len(tids)):
            ta, tb = tids[ia], tids[ib]
            out[f"{ta}-{tb}"] = round(float(np.linalg.norm(centers[tb] - centers[ta])), 4)
    return out


def check_frozen_map_distance_consistency(
    frozen_world_tags: dict[int, np.ndarray],
    measured_pairs: dict[tuple[int, int], PairMeasurement],
    *,
    tol_m: float = 0.055,
) -> tuple[bool, float, dict[str, float]]:
    """Compare live measured pairwise tag distances against a candidate or frozen tag map."""
    pair_diffs: dict[str, float] = {}
    max_err = 0.0
    for (ti, tj), pm in sorted(measured_pairs.items()):
        if ti not in frozen_world_tags or tj not in frozen_world_tags:
            continue
        ci = np.asarray(frozen_world_tags[ti], dtype=np.float64).mean(axis=0)[:2]
        cj = np.asarray(frozen_world_tags[tj], dtype=np.float64).mean(axis=0)[:2]
        d_map = float(np.linalg.norm(cj - ci))
        err = abs(float(pm.dist_m) - d_map)
        pair_diffs[f"{ti}-{tj}"] = round(err, 4)
        if err > max_err:
            max_err = err
    if not pair_diffs:
        return True, 0.0, {}
    return max_err <= float(tol_m), float(max_err), pair_diffs


@dataclass(frozen=True)
class ServoKinematics:
    """Calibrated pan-on-base / tilt-on-camera SO(3) gimbal model."""

    base_pan_deg: float
    base_tilt_deg: float
    base_wfc: np.ndarray
    w_pan_rad_per_deg: np.ndarray
    w_tilt_rad_per_deg: np.ndarray
    rms_deg: float

    def predict_wfc(self, pan_deg: float, tilt_deg: float) -> np.ndarray:
        dp = float(pan_deg) - self.base_pan_deg
        dt = float(tilt_deg) - self.base_tilt_deg
        r_pan, _ = cv2.Rodrigues(self.w_pan_rad_per_deg * dp)
        r_tilt, _ = cv2.Rodrigues(self.w_tilt_rad_per_deg * dt)
        return _so3_project(r_pan @ self.base_wfc @ r_tilt)


def fit_servo_kinematics(
    samples: list[tuple[float, float, np.ndarray]],
    *,
    max_rms_deg: float = 10.0,
) -> ServoKinematics | None:
    """Fit w_pan, w_tilt, and R0 from (pan_deg, tilt_deg, world_from_camera) tuples."""
    if len(samples) < 3:
        return None
    pans = np.array([float(s[0]) for s in samples], dtype=np.float64)
    tilts = np.array([float(s[1]) for s in samples], dtype=np.float64)
    rotations = [_so3_project(np.asarray(s[2], dtype=np.float64)) for s in samples]

    if (pans.max() - pans.min()) < 1.0 and (tilts.max() - tilts.min()) < 1.0:
        return None

    mid_idx = int(np.argmin((pans - np.median(pans)) ** 2 + (tilts - np.median(tilts)) ** 2))
    base_pan = float(pans[mid_idx])
    base_tilt = float(tilts[mid_idx])
    r0_init = rotations[mid_idx].copy()

    # Initialize pan axis from pure-pan pairs (world-frame left multiplication).
    pan_vecs: list[np.ndarray] = []
    tilt_vecs: list[np.ndarray] = []
    for i in range(len(samples)):
        for j in range(i + 1, len(samples)):
            dp = pans[j] - pans[i]
            dt = tilts[j] - tilts[i]
            if abs(dt) <= 2.0 and abs(dp) >= 4.0:
                rv, _ = cv2.Rodrigues(rotations[j] @ rotations[i].T)
                pan_vecs.append(rv.reshape(3) / dp)
            if abs(dp) <= 2.0 and abs(dt) >= 4.0:
                rv, _ = cv2.Rodrigues(rotations[i].T @ rotations[j])
                tilt_vecs.append(rv.reshape(3) / dt)

    deg2rad = math.pi / 180.0
    w_pan_0 = (
        np.median(np.vstack(pan_vecs), axis=0)
        if pan_vecs
        else np.array([0.0, 0.0, deg2rad], dtype=np.float64)
    )
    w_tilt_0 = (
        np.median(np.vstack(tilt_vecs), axis=0)
        if tilt_vecs
        else np.array([deg2rad, 0.0, 0.0], dtype=np.float64)
    )

    params = np.concatenate([w_pan_0, w_tilt_0, np.zeros(3, dtype=np.float64)])

    def _eval_res(p: np.ndarray) -> np.ndarray:
        wp = p[0:3]
        wt = p[3:6]
        dr0, _ = cv2.Rodrigues(p[6:9])
        r0 = r0_init @ dr0
        res_list: list[np.ndarray] = []
        for pan_v, tilt_v, r_obs in zip(pans, tilts, rotations):
            r_pan, _ = cv2.Rodrigues(wp * (pan_v - base_pan))
            r_tilt, _ = cv2.Rodrigues(wt * (tilt_v - base_tilt))
            r_pred = r_pan @ r0 @ r_tilt
            err_rv, _ = cv2.Rodrigues(r_obs.T @ r_pred)
            res_list.append(err_rv.reshape(3))
        return np.concatenate(res_list)

    r_cur = _eval_res(params)
    cost_cur = float(np.dot(r_cur, r_cur))
    lam = 1e-2
    eps = 1e-6
    n_p = len(params)

    for _ in range(25):
        jac = np.empty((len(r_cur), n_p), dtype=np.float64)
        for j in range(n_p):
            p_plus = params.copy()
            p_plus[j] += eps
            jac[:, j] = (_eval_res(p_plus) - r_cur) / eps
        jtj = jac.T @ jac
        jtr = jac.T @ r_cur
        diag = np.maximum(np.diag(jtj), 1e-8)
        accepted = False
        for _try in range(6):
            a_mat = jtj + lam * np.diag(diag)
            try:
                step = -np.linalg.solve(a_mat, jtr)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            cand = params + step
            r_cand = _eval_res(cand)
            cost_cand = float(np.dot(r_cand, r_cand))
            if cost_cand < cost_cur:
                params = cand
                r_cur = r_cand
                cost_cur = cost_cand
                lam = max(1e-6, lam * 0.3)
                accepted = True
                if float(np.linalg.norm(step)) < 1e-6:
                    break
                break
            lam *= 5.0
        if not accepted or float(np.linalg.norm(jtr)) < 1e-6:
            break

    dr0_final, _ = cv2.Rodrigues(params[6:9])
    base_wfc = _so3_project(r0_init @ dr0_final)
    per_frame_err_deg = [
        math.degrees(float(np.linalg.norm(r_cur[i * 3 : (i + 1) * 3]))) for i in range(len(samples))
    ]
    rms_deg = math.sqrt(sum(e * e for e in per_frame_err_deg) / max(1, len(per_frame_err_deg)))
    if not math.isfinite(rms_deg) or rms_deg > max_rms_deg:
        return None
    return ServoKinematics(
        base_pan_deg=base_pan,
        base_tilt_deg=base_tilt,
        base_wfc=base_wfc,
        w_pan_rad_per_deg=params[0:3].copy(),
        w_tilt_rad_per_deg=params[3:6].copy(),
        rms_deg=round(rms_deg, 3),
    )


@dataclass(frozen=True)
class FrozenStaticMap:
    """Immutable calibrated global static tank map after initial scan & freeze."""

    world_tags: dict[int, np.ndarray]
    tag_centers_xy: dict[int, tuple[float, float]]
    mount_center: np.ndarray
    servo_kinematics: ServoKinematics | None
    target_xy: tuple[float, float] | None
    rms_px: float
    mapped_ids: list[int]
    co_visible_edges: list[tuple[int, int]]
    frame_count: int
    isolated_registered_ids: tuple[int, ...] = ()
    frame_size_px: tuple[int, int] | None = None

    def pair_distances_m(self) -> dict[str, float]:
        return compute_map_pair_distances(self.world_tags)

    def to_dict(self) -> dict[str, object]:
        sk = None
        if self.servo_kinematics is not None:
            sk = {
                "base_pan_deg": float(self.servo_kinematics.base_pan_deg),
                "base_tilt_deg": float(self.servo_kinematics.base_tilt_deg),
                "base_wfc": [[float(v) for v in row] for row in self.servo_kinematics.base_wfc],
                "w_pan_rad_per_deg": [float(v) for v in self.servo_kinematics.w_pan_rad_per_deg],
                "w_tilt_rad_per_deg": [float(v) for v in self.servo_kinematics.w_tilt_rad_per_deg],
                "rms_deg": float(self.servo_kinematics.rms_deg),
            }
        return {
            "version": 1,
            "world_tags": {
                str(tid): [[float(v) for v in corner] for corner in pts]
                for tid, pts in sorted(self.world_tags.items())
            },
            "tag_centers_xy": {
                str(tid): [float(xy[0]), float(xy[1])]
                for tid, xy in sorted(self.tag_centers_xy.items())
            },
            "mount_center": [float(v) for v in self.mount_center],
            "servo_kinematics": sk,
            "target_xy": [float(self.target_xy[0]), float(self.target_xy[1])] if self.target_xy is not None else None,
            "rms_px": float(self.rms_px),
            "mapped_ids": [int(t) for t in self.mapped_ids],
            "co_visible_edges": [[int(a), int(b)] for a, b in self.co_visible_edges],
            "isolated_registered_ids": [int(t) for t in self.isolated_registered_ids],
            "frame_count": int(self.frame_count),
            "frame_size_px": [int(self.frame_size_px[0]), int(self.frame_size_px[1])] if self.frame_size_px else None,
        }

    @classmethod
    def from_dict(cls, data: dict[str, object]) -> "FrozenStaticMap":
        world_tags = {
            int(tid): np.asarray(pts, dtype=np.float64).reshape(4, 3)
            for tid, pts in dict(data["world_tags"]).items()  # type: ignore[arg-type]
        }
        tag_centers_xy = {
            int(tid): (float(xy[0]), float(xy[1]))
            for tid, xy in dict(data["tag_centers_xy"]).items()  # type: ignore[arg-type]
        }
        mount_center = np.asarray(data["mount_center"], dtype=np.float64).reshape(3)
        sk_raw = data.get("servo_kinematics")
        sk = None
        if isinstance(sk_raw, dict):
            sk = ServoKinematics(
                base_pan_deg=float(sk_raw["base_pan_deg"]),
                base_tilt_deg=float(sk_raw["base_tilt_deg"]),
                base_wfc=np.asarray(sk_raw["base_wfc"], dtype=np.float64).reshape(3, 3),
                w_pan_rad_per_deg=np.asarray(sk_raw["w_pan_rad_per_deg"], dtype=np.float64).reshape(3),
                w_tilt_rad_per_deg=np.asarray(sk_raw["w_tilt_rad_per_deg"], dtype=np.float64).reshape(3),
                rms_deg=float(sk_raw["rms_deg"]),
            )
        t_raw = data.get("target_xy")
        target_xy = (float(t_raw[0]), float(t_raw[1])) if isinstance(t_raw, (list, tuple)) and len(t_raw) == 2 else None
        fs_raw = data.get("frame_size_px")
        frame_size = (int(fs_raw[0]), int(fs_raw[1])) if isinstance(fs_raw, (list, tuple)) and len(fs_raw) == 2 else None
        return cls(
            world_tags=world_tags,
            tag_centers_xy=tag_centers_xy,
            mount_center=mount_center,
            servo_kinematics=sk,
            target_xy=target_xy,
            rms_px=float(data["rms_px"]),
            mapped_ids=[int(t) for t in data.get("mapped_ids", [])],  # type: ignore[attr-defined]
            co_visible_edges=[(int(e[0]), int(e[1])) for e in data.get("co_visible_edges", [])],  # type: ignore[attr-defined]
            isolated_registered_ids=tuple(int(t) for t in data.get("isolated_registered_ids", [])),  # type: ignore[attr-defined]
            frame_count=int(data.get("frame_count", 0)),
            frame_size_px=frame_size,
        )


def save_frozen_map(path: Path, frozen: FrozenStaticMap) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(frozen.to_dict(), indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def load_frozen_map(path: Path) -> FrozenStaticMap | None:
    path = Path(path)
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or not data.get("world_tags"):
            return None
        return FrozenStaticMap.from_dict(data)
    except (OSError, ValueError, KeyError, TypeError):
        return None


@dataclass
class _SolvedTagView:
    r_c_t: np.ndarray
    t_c_t: np.ndarray
    c_t: np.ndarray
    obs_px: np.ndarray
    c_unit: np.ndarray
    rms_px: float
    candidates: tuple[tuple[np.ndarray, np.ndarray, np.ndarray, float], ...] = ()


@dataclass
class _FrameRecord:
    pan_deg: float
    tilt_deg: float
    views: dict[int, _SolvedTagView]
    target_ray_cam: np.ndarray | None = None
    key: tuple[int, ...] = field(default_factory=tuple)


_CARDINAL_DIRS: dict[int, tuple[float, float]] = {
    1: (1.0, 0.0),   # East (+X)
    2: (-1.0, 0.0),  # West (-X)
    3: (0.0, -1.0),  # South (-Y)
    4: (0.0, 1.0),   # North (+Y)
}


def _tag_se2_from_corners(corners: np.ndarray) -> tuple[float, float, float]:
    pts = np.asarray(corners, dtype=np.float64).reshape(4, 3)
    ctr = pts.mean(axis=0)
    obs_x = 0.5 * ((pts[1] - pts[0]) + (pts[2] - pts[3]))
    yaw = math.atan2(float(obs_x[1]), float(obs_x[0]))
    return float(ctr[0]), float(ctr[1]), yaw


def _solve_single_tag_pnp_raw(
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    obs_px: np.ndarray,
    local_tag_pts: np.ndarray,
) -> _SolvedTagView | None:
    pts_px = np.asarray(obs_px, dtype=np.float64).reshape(4, 2)
    if not np.isfinite(pts_px).all():
        return None
    try:
        ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            local_tag_pts,
            pts_px,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        undist = cv2.undistortPoints(pts_px.reshape(-1, 1, 2), camera_matrix, dist_coeffs).reshape(4, 2)
    except cv2.error:
        return None
    if not ok or not rvecs:
        return None

    c_rays = np.column_stack((undist, np.ones(4, dtype=np.float64)))
    c_unit = c_rays / np.linalg.norm(c_rays, axis=1, keepdims=True)

    valid_cands: list[tuple[np.ndarray, np.ndarray, np.ndarray, float]] = []
    for rv, tv in zip(rvecs, tvecs):
        r_ct, _ = cv2.Rodrigues(rv)
        t_ct = tv.reshape(3)
        if not np.isfinite(r_ct).all() or not np.isfinite(t_ct).all():
            continue
        if ((local_tag_pts @ r_ct.T + t_ct)[:, 2] <= 0.05).any():
            continue
        c_t = -r_ct.T @ t_ct
        if c_t[2] <= 0.05:
            continue
        proj, _ = cv2.projectPoints(local_tag_pts, rv, tv, camera_matrix, dist_coeffs)
        diff = proj.reshape(4, 2) - pts_px
        rms = float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1))))
        if rms <= 12.0:
            valid_cands.append((r_ct, t_ct, c_t, rms))
    if not valid_cands:
        return None
    valid_cands.sort(key=lambda item: item[3])
    r0, t0, c0, rms0 = valid_cands[0]
    return _SolvedTagView(
        r_c_t=r0,
        t_c_t=t0,
        c_t=c0,
        obs_px=pts_px.copy(),
        c_unit=c_unit,
        rms_px=rms0,
        candidates=tuple(valid_cands[:2]),
    )


def _match_covisible_pair(i: int, j: int, vi: _SolvedTagView, vj: _SolvedTagView, *, min_dist_m: float = 0.0, max_dist_m: float = 1e6) -> PairMeasurement | None:
    cands_i = vi.candidates or ((vi.r_c_t, vi.t_c_t, vi.c_t, vi.rms_px),)
    cands_j = vj.candidates or ((vj.r_c_t, vj.t_c_t, vj.c_t, vj.rms_px),)
    best_pair: PairMeasurement | None = None
    for r_ci, t_ci, ct_i, rms_i in cands_i:
        for r_cj, t_cj, ct_j, rms_j in cands_j:
            r_ij = r_ci.T @ r_cj
            t_ij = r_ci.T @ (t_cj - t_ci)
            rzz = float(r_ij[2, 2])
            dz = abs(float(t_ij[2]))
            if rzz < 0.85 or dz > 0.15:
                continue
            dx, dy = float(t_ij[0]), float(t_ij[1])
            dist_m = math.hypot(dx, dy)
            if dist_m < min_dist_m or dist_m > max_dist_m:
                continue
            score = (1.0 - rzz) * 5.0 + dz + 0.01 * (rms_i + rms_j)
            dyaw = math.atan2(float(r_ij[1, 0]), float(r_ij[0, 0]))
            if best_pair is None or score < best_pair.score:
                best_pair = PairMeasurement(
                    tag_i=i,
                    tag_j=j,
                    dx=dx,
                    dy=dy,
                    dyaw=dyaw,
                    dist_m=dist_m,
                    ct_i=ct_i,
                    ct_j=ct_j,
                    score=score,
                )
    return best_pair


def measure_covisible_pairs(
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    tag_corners: dict[int, np.ndarray],
    fixed_tag_size_m: float,
    *,
    ids: list[int] | tuple[int, ...] | None = None,
    max_pair_dist_m: float = 1.45,
) -> tuple[dict[int, _SolvedTagView], dict[tuple[int, int], PairMeasurement]]:
    """Solve single-tag IPPE poses and return disambiguated coplanar relative pair distances."""
    half = float(fixed_tag_size_m) * 0.5
    local_pts = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float64,
    )
    k_mat = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    d_vec = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    cand_ids = sorted(int(t) for t in (ids if ids is not None else tag_corners.keys()) if int(t) in tag_corners)
    views: dict[int, _SolvedTagView] = {}
    for tid in cand_ids:
        solved = _solve_single_tag_pnp_raw(k_mat, d_vec, tag_corners[tid], local_pts)
        if solved is not None:
            views[tid] = solved
    solved_ids = sorted(views.keys())
    pairs: dict[tuple[int, int], PairMeasurement] = {}
    for idx_a in range(len(solved_ids)):
        for idx_b in range(idx_a + 1, len(solved_ids)):
            ti, tj = solved_ids[idx_a], solved_ids[idx_b]
            pm = _match_covisible_pair(ti, tj, views[ti], views[tj], min_dist_m=0.06, max_dist_m=max_pair_dist_m)
            if pm is not None:
                pairs[(ti, tj)] = pm
    return views, pairs


def _build_se2_adjacency(
    edges: dict[tuple[int, int], tuple[float, float, float, int]],
) -> dict[int, list[tuple[int, float, float, float, int]]]:
    adj: dict[int, list[tuple[int, float, float, float, int]]] = {}
    for (i, j), (dx_m, dy_m, dyaw_m, w) in edges.items():
        adj.setdefault(i, []).append((j, dx_m, dy_m, dyaw_m, w))
        c, s = math.cos(-dyaw_m), math.sin(-dyaw_m)
        rx = -(c * dx_m - s * dy_m)
        ry = -(s * dx_m + c * dy_m)
        adj.setdefault(j, []).append((i, rx, ry, _wrap_rad(-dyaw_m), w))
    return adj


def _bfs_place_tags(
    adj: dict[int, list[tuple[int, float, float, float, int]]],
    seed: int,
    seed_pose: tuple[float, float, float],
) -> dict[int, tuple[float, float, float]]:
    poses: dict[int, tuple[float, float, float]] = {seed: seed_pose}
    queue: deque[int] = deque([seed])
    while queue:
        u = queue.popleft()
        xu, yu, yaw_u = poses[u]
        cu, su = math.cos(yaw_u), math.sin(yaw_u)
        for v, dx, dy, dyaw, _w in sorted(adj.get(u, []), key=lambda item: (-item[4], item[0])):
            if v in poses:
                continue
            xv = xu + (cu * dx - su * dy)
            yv = yu + (su * dx + cu * dy)
            poses[v] = (xv, yv, _wrap_rad(yaw_u + dyaw))
            queue.append(v)
    return poses


def _canonical_se2_align_cardinal(
    tags_map: dict[int, np.ndarray],
    cam_center: np.ndarray,
    *,
    floor_z_m: float,
    tank_radius_m: float = 0.60,
    nominal_anchor_radius_m: float = 0.5203,
) -> tuple[dict[int, np.ndarray], dict[int, tuple[float, float]], np.ndarray]:
    centers_xy: dict[int, np.ndarray] = {tid: pts.mean(axis=0)[:2] for tid, pts in tags_map.items()}
    cardinal_centers = {tid: centers_xy[tid] for tid in sorted(tags_map.keys()) if tid in _CARDINAL_DIRS}
    alpha = 0.0
    origin_xy = np.zeros(2, dtype=np.float64)

    if len(cardinal_centers) >= 2:
        if (1 in cardinal_centers and 2 in cardinal_centers) and (3 in cardinal_centers and 4 in cardinal_centers):
            origin_xy = 0.5 * (
                0.5 * (cardinal_centers[1] + cardinal_centers[2])
                + 0.5 * (cardinal_centers[3] + cardinal_centers[4])
            )
        elif 1 in cardinal_centers and 2 in cardinal_centers:
            origin_xy = 0.5 * (cardinal_centers[1] + cardinal_centers[2])
        elif 3 in cardinal_centers and 4 in cardinal_centers:
            origin_xy = 0.5 * (cardinal_centers[3] + cardinal_centers[4])
        else:
            origin_xy = np.mean(np.vstack(list(cardinal_centers.values())), axis=0)

        sin_sum = 0.0
        cos_sum = 0.0
        if (1 in cardinal_centers and 2 in cardinal_centers) or (3 in cardinal_centers and 4 in cardinal_centers):
            for tid, p_xy in cardinal_centers.items():
                q = p_xy - origin_xy
                d = _CARDINAL_DIRS[tid]
                sin_sum += float(q[0] * d[1] - q[1] * d[0])
                cos_sum += float(q[0] * d[0] + q[1] * d[1])
            if math.hypot(sin_sum, cos_sum) > 1e-6:
                alpha = math.atan2(sin_sum, cos_sum)
        else:
            cids = sorted(cardinal_centers.keys())
            r_estimates: list[float] = []
            for ia in range(len(cids)):
                for ib in range(ia + 1, len(cids)):
                    ta, tb = cids[ia], cids[ib]
                    q = cardinal_centers[tb] - cardinal_centers[ta]
                    da = _CARDINAL_DIRS[ta]
                    db = _CARDINAL_DIRS[tb]
                    d = (db[0] - da[0], db[1] - da[1])
                    d_meas = float(np.linalg.norm(q))
                    dir_norm = math.hypot(d[0], d[1])
                    if dir_norm > 1e-6 and d_meas > 0.05:
                        r_estimates.append(d_meas / dir_norm)
                    sin_sum += float(q[0] * d[1] - q[1] * d[0])
                    cos_sum += float(q[0] * d[0] + q[1] * d[1])
            if math.hypot(sin_sum, cos_sum) > 1e-6:
                alpha = math.atan2(sin_sum, cos_sum)
            eff_radius = (
                float(np.clip(np.median(r_estimates), 0.12, tank_radius_m))
                if r_estimates
                else nominal_anchor_radius_m
            )
            rz_tmp = _rot_z(alpha)[:2, :2]
            offsets = [
                rz_tmp @ p_xy - eff_radius * np.array(_CARDINAL_DIRS[tid], dtype=np.float64)
                for tid, p_xy in cardinal_centers.items()
            ]
            mean_offset = np.mean(np.vstack(offsets), axis=0)
            origin_xy = rz_tmp.T @ mean_offset

    rz_align = _rot_z(alpha)
    origin_3d = np.array([float(origin_xy[0]), float(origin_xy[1]), 0.0], dtype=np.float64)
    aligned_tags: dict[int, np.ndarray] = {}
    aligned_centers_xy: dict[int, tuple[float, float]] = {}
    for tid in sorted(tags_map.keys()):
        pts_al = (tags_map[tid] - origin_3d) @ rz_align.T
        pts_al[:, 2] = floor_z_m
        aligned_tags[tid] = pts_al
        ctr = pts_al.mean(axis=0)
        aligned_centers_xy[tid] = (round(float(ctr[0]), 4), round(float(ctr[1]), 4))
    mount_al = (cam_center - origin_3d) @ rz_align.T
    return aligned_tags, aligned_centers_xy, mount_al


def _refine_tag_se2_lm(
    init_pose: tuple[float, float, float],
    obs_frames: list[tuple[np.ndarray, np.ndarray]],
    mount_center: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    *,
    tag_size_m: float,
    floor_z_m: float,
    max_rms_px: float = 12.0,
) -> np.ndarray | None:
    params = np.array(init_pose, dtype=np.float64)

    def _eval_res(p: np.ndarray) -> np.ndarray:
        pts = tag_corners_from_pose(float(p[0]), float(p[1]), float(p[2]), tag_size_m, floor_z_m)
        out: list[np.ndarray] = []
        for wfc_k, px_k in obs_frames[:10]:
            rot = wfc_k.T
            trans = -rot @ mount_center
            rv, _ = cv2.Rodrigues(rot)
            proj, _ = cv2.projectPoints(pts, rv, trans, camera_matrix, dist_coeffs)
            out.append((proj.reshape(4, 2) - px_k).reshape(-1))
        return np.concatenate(out)

    r_cur = _eval_res(params)
    cost_cur = float(np.dot(r_cur, r_cur))
    lam = 1e-2
    eps = 1e-5
    for _ in range(10):
        jac = np.empty((len(r_cur), 3), dtype=np.float64)
        for j in range(3):
            p_p = params.copy()
            p_p[j] += eps
            jac[:, j] = (_eval_res(p_p) - r_cur) / eps
        jtj = jac.T @ jac
        jtr = jac.T @ r_cur
        diag = np.maximum(np.diag(jtj), 1e-6)
        accepted = False
        for _try in range(4):
            try:
                step = -np.linalg.solve(jtj + lam * np.diag(diag), jtr)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            cand = params + step
            r_c = _eval_res(cand)
            c_c = float(np.dot(r_c, r_c))
            if c_c < cost_cur:
                params, r_cur, cost_cur = cand, r_c, c_c
                lam = max(1e-6, lam * 0.3)
                accepted = True
                break
            lam *= 5.0
        if not accepted or float(np.linalg.norm(jtr)) < 1e-5:
            break

    rms = float(np.sqrt(np.mean(np.sum(r_cur.reshape(-1, 2) ** 2, axis=1))))
    if not math.isfinite(rms) or rms > max_rms_px:
        return None
    return tag_corners_from_pose(float(params[0]), float(params[1]), float(params[2]), tag_size_m, floor_z_m)


def solve_layout_free_multitag_frame(
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    tag_corners: dict[int, np.ndarray],
    ids: list[int],
    *,
    fixed_tag_size_m: float,
    floor_z_m: float,
    water_z_m: float,
    tank_radius_m: float = 0.60,
    nominal_anchor_radius_m: float = 0.5203,
    max_reprojection_error_px: float = 15.0,
    existing_learned_tags: dict[int, np.ndarray] | None = None,
) -> tuple[np.ndarray, np.ndarray, float, dict[int, np.ndarray], dict[tuple[int, int], PairMeasurement]] | None:
    """Solve camera pose and tag coordinates directly from co-visible IPPE 3D distances without assuming fixed placements."""
    k_mat = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    d_vec = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    views, pairs = measure_covisible_pairs(
        k_mat,
        d_vec,
        tag_corners,
        fixed_tag_size_m,
        ids=ids,
        max_pair_dist_m=2.2 * float(tank_radius_m) + 0.25,
    )
    if not pairs:
        return None

    edges = {key: (pm.dx, pm.dy, pm.dyaw, 1) for key, pm in pairs.items()}
    adj = _build_se2_adjacency(edges)
    if not adj:
        return None

    use_existing = False
    if existing_learned_tags:
        overlap = sorted(set(adj.keys()) & set(existing_learned_tags.keys()))
        if overlap:
            consistent, _, _ = check_frozen_map_distance_consistency(existing_learned_tags, pairs, tol_m=0.055)
            use_existing = consistent

    if use_existing and existing_learned_tags is not None:
        seed = max(
            (set(adj.keys()) & set(existing_learned_tags.keys())),
            key=lambda tid: (len(adj[tid]), -tid),
        )
        poses = _bfs_place_tags(adj, seed, _tag_se2_from_corners(existing_learned_tags[seed]))
        aligned_tags = {
            tid: (
                existing_learned_tags[tid].copy()
                if tid in existing_learned_tags
                else tag_corners_from_pose(*pose, fixed_tag_size_m, floor_z_m)
            )
            for tid, pose in sorted(poses.items())
        }
    else:
        seed = max(adj.keys(), key=lambda tid: (len(adj[tid]), -tid))
        poses = _bfs_place_tags(adj, seed, (0.0, 0.0, 0.0))
        if len(poses) < 2:
            return None
        c_samples: list[np.ndarray] = []
        for tid, (x, y, yaw) in poses.items():
            if tid in views:
                p_tag = np.array([x, y, floor_z_m], dtype=np.float64)
                c_samples.append(p_tag + _rot_z(yaw) @ views[tid].c_t)
        c_seed = np.median(np.vstack(c_samples), axis=0) if c_samples else np.array([0.0, 0.0, 0.75], dtype=np.float64)
        raw_tags = {
            tid: tag_corners_from_pose(px, py, pyaw, fixed_tag_size_m, floor_z_m)
            for tid, (px, py, pyaw) in poses.items()
        }
        aligned_tags, _, _ = _canonical_se2_align_cardinal(
            raw_tags,
            c_seed,
            floor_z_m=floor_z_m,
            tank_radius_m=tank_radius_m,
            nominal_anchor_radius_m=nominal_anchor_radius_m,
        )

    conn_ids = sorted(aligned_tags.keys())
    if len(conn_ids) < 2:
        return None
    pts_all = np.vstack([aligned_tags[tid] for tid in conn_ids])
    pxs_all = np.vstack([views[tid].obs_px for tid in conn_ids])
    try:
        _, rotations, translations, _ = cv2.solvePnPGeneric(
            pts_all, pxs_all, k_mat, d_vec, flags=cv2.SOLVEPNP_SQPNP
        )
    except cv2.error:
        return None

    best: tuple[float, np.ndarray, np.ndarray] | None = None
    for rv, tv in zip(rotations, translations):
        rot, _ = cv2.Rodrigues(rv)
        trans = tv.reshape(3)
        if not np.isfinite(rot).all() or not np.isfinite(trans).all():
            continue
        if ((pts_all @ rot.T + trans)[:, 2] <= 0.0).any():
            continue
        cam_center = -rot.T @ trans
        if cam_center[2] <= float(water_z_m):
            continue
        proj, _ = cv2.projectPoints(pts_all, rv, tv, k_mat, d_vec)
        diff = proj.reshape(-1, 2) - pxs_all
        rms = float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1))))
        if rms <= float(max_reprojection_error_px):
            if best is None or rms < best[0]:
                best = (rms, rot.T, cam_center)
    if best is None:
        return None
    return best[1], best[2], best[0], aligned_tags, pairs


def expand_frozen_map_with_covisible_tag(
    frozen: FrozenStaticMap,
    new_tid: int,
    frames: list[ScanFrame],
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    *,
    fixed_tag_size_m: float,
    floor_z_m: float,
    tank_radius_m: float = 0.60,
) -> FrozenStaticMap | None:
    """Register an unseen floor tag observed alongside frozen anchors without moving frozen anchors or mount center."""
    if new_tid in frozen.world_tags or not frames:
        return None
    k_mat = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    d_vec = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)

    est_poses: list[tuple[float, float, float]] = []
    obs_frames: list[tuple[np.ndarray, np.ndarray]] = []
    new_edges: set[tuple[int, int]] = set(frozen.co_visible_edges)

    for frame in frames:
        if new_tid not in frame.tag_corners:
            continue
        ref_ids = sorted(tid for tid in frozen.world_tags if tid in frame.tag_corners)
        if not ref_ids:
            continue
        views, pairs = measure_covisible_pairs(
            k_mat,
            d_vec,
            frame.tag_corners,
            fixed_tag_size_m,
            ids=[*ref_ids, new_tid],
            max_pair_dist_m=2.2 * float(tank_radius_m) + 0.25,
        )
        if new_tid not in views:
            continue
        used_refs = [tid for tid in ref_ids if tid in views]
        if not used_refs:
            continue

        pts_ref = np.vstack([frozen.world_tags[tid] for tid in used_refs])
        rays_ref = np.vstack([views[tid].c_unit for tid in used_refs])
        wfc_k = wahba_rotation(frozen.mount_center, pts_ref, rays_ref)
        if wfc_k is None:
            continue

        frame_poses: list[tuple[float, float, float]] = []
        for ref_id in used_refs:
            pair_key = (min(ref_id, new_tid), max(ref_id, new_tid))
            pm = pairs.get(pair_key)
            if pm is None:
                continue
            rx, ry, ryaw = _tag_se2_from_corners(frozen.world_tags[ref_id])
            if ref_id < new_tid:
                dx, dy, dyaw = pm.dx, pm.dy, pm.dyaw
            else:
                c_inv, s_inv = math.cos(-pm.dyaw), math.sin(-pm.dyaw)
                dx = -(c_inv * pm.dx - s_inv * pm.dy)
                dy = -(s_inv * pm.dx + c_inv * pm.dy)
                dyaw = _wrap_rad(-pm.dyaw)
            cr, sr = math.cos(ryaw), math.sin(ryaw)
            nx = rx + (cr * dx - sr * dy)
            ny = ry + (sr * dx + cr * dy)
            nyaw = _wrap_rad(ryaw + dyaw)
            if math.hypot(nx, ny) <= float(tank_radius_m) + 0.25:
                frame_poses.append((nx, ny, nyaw))
                new_edges.add(pair_key)
        if not frame_poses:
            continue
        est_poses.append((
            float(np.median([p[0] for p in frame_poses])),
            float(np.median([p[1] for p in frame_poses])),
            _circular_median_rad([p[2] for p in frame_poses]),
        ))
        obs_frames.append((wfc_k, views[new_tid].obs_px))

    if len(est_poses) < 2:
        return None

    # Distance-consistency MAD filter across frames
    if len(est_poses) >= 4:
        med_xy = np.array([np.median([p[0] for p in est_poses]), np.median([p[1] for p in est_poses])], dtype=np.float64)
        dists = [math.hypot(p[0] - med_xy[0], p[1] - med_xy[1]) for p in est_poses]
        mad = float(np.median(dists))
        thresh = max(0.04, 2.5 * 1.4826 * mad)
        inliers = [p for p, d in zip(est_poses, dists) if d <= thresh]
        if len(inliers) >= 2:
            est_poses = inliers

    init_pose = (
        float(np.median([p[0] for p in est_poses])),
        float(np.median([p[1] for p in est_poses])),
        _circular_median_rad([p[2] for p in est_poses]),
    )
    refined_pts = _refine_tag_se2_lm(
        init_pose,
        obs_frames,
        frozen.mount_center,
        k_mat,
        d_vec,
        tag_size_m=fixed_tag_size_m,
        floor_z_m=floor_z_m,
        max_rms_px=10.0,
    )
    if refined_pts is None:
        return None
    ctr = refined_pts.mean(axis=0)
    if math.hypot(float(ctr[0]), float(ctr[1])) > float(tank_radius_m) + 0.25:
        return None

    new_tags = {tid: pts.copy() for tid, pts in frozen.world_tags.items()}
    new_tags[int(new_tid)] = refined_pts
    new_centers = dict(frozen.tag_centers_xy)
    new_centers[int(new_tid)] = (round(float(ctr[0]), 4), round(float(ctr[1]), 4))
    new_iso = tuple(tid for tid in frozen.isolated_registered_ids if tid != int(new_tid))
    return FrozenStaticMap(
        world_tags=new_tags,
        tag_centers_xy=new_centers,
        mount_center=frozen.mount_center.copy(),
        servo_kinematics=frozen.servo_kinematics,
        target_xy=frozen.target_xy,
        rms_px=frozen.rms_px,
        mapped_ids=sorted(new_tags.keys()),
        co_visible_edges=sorted(new_edges),
        isolated_registered_ids=new_iso,
        frame_count=frozen.frame_count + len(obs_frames),
        frame_size_px=frozen.frame_size_px,
    )


class StaticMapBuilder:
    """Collect calm-water multi-view frames, build AprilTag Pose-Graph, and solve Fixed-Mount BA."""

    _CARDINAL_DIRS: dict[int, tuple[float, float]] = _CARDINAL_DIRS

    def __init__(
        self,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
        *,
        fixed_tag_size_m: float,
        water_z_m: float = 0.0,
        floor_z_m: float = -0.21,
        expected_tag_ids: tuple[int, ...] = (1, 2, 3, 4),
        tank_radius_m: float = 0.60,
        nominal_anchor_radius_m: float = 0.5203,
        max_frames: int = 80,
    ) -> None:
        self._K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
        self._dist = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
        self._tag_size_m = float(fixed_tag_size_m)
        self._water_z_m = float(water_z_m)
        self._floor_z_m = float(floor_z_m)
        self._expected_ids = tuple(int(t) for t in expected_tag_ids)
        self._tank_radius_m = float(tank_radius_m)
        self._nominal_anchor_radius_m = float(nominal_anchor_radius_m)
        self._max_frames = max(10, int(max_frames))

        half = self._tag_size_m * 0.5
        self._local_tag_pts = np.array(
            [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
            dtype=np.float64,
        )
        self._frames: list[_FrameRecord] = []

    def reset(self) -> None:
        self._frames.clear()

    def progress(self) -> dict[str, object]:
        seen_ids: set[int] = set()
        edges: set[tuple[int, int]] = set()
        covis_frames = 0
        pair_dists: dict[tuple[int, int], list[float]] = {}
        for rec in self._frames:
            tids = sorted(rec.views.keys())
            seen_ids.update(tids)
            if len(tids) >= 2:
                covis_frames += 1
                for idx_a in range(len(tids)):
                    for idx_b in range(idx_a + 1, len(tids)):
                        i, j = tids[idx_a], tids[idx_b]
                        edges.add((i, j))
                        pm = _match_covisible_pair(i, j, rec.views[i], rec.views[j])
                        if pm is not None:
                            pair_dists.setdefault((i, j), []).append(pm.dist_m)
        pair_distances_m = {
            f"{i}-{j}": round(float(np.median(ds)), 4)
            for (i, j), ds in sorted(pair_dists.items())
            if ds
        }
        return {
            "frame_count": len(self._frames),
            "covisible_frames": covis_frames,
            "seen_tag_ids": sorted(seen_ids),
            "co_visible_edges": [list(e) for e in sorted(edges)],
            "pair_distances_m": pair_distances_m,
        }

    def _solve_single_tag_pnp(self, obs_px: np.ndarray) -> _SolvedTagView | None:
        return _solve_single_tag_pnp_raw(self._K, self._dist, obs_px, self._local_tag_pts)

    def add_frame(self, frame: ScanFrame) -> bool:
        views: dict[int, _SolvedTagView] = {}
        for tid in self._expected_ids:
            if tid in frame.tag_corners:
                solved = self._solve_single_tag_pnp(frame.tag_corners[tid])
                if solved is not None:
                    views[int(tid)] = solved
        if not views:
            return False

        target_ray_cam: np.ndarray | None = None
        if frame.target_px is not None:
            t_px = np.asarray(frame.target_px, dtype=np.float64).reshape(1, 1, 2)
            if np.isfinite(t_px).all():
                try:
                    undist_t = cv2.undistortPoints(t_px, self._K, self._dist).reshape(2)
                    target_ray_cam = np.array([undist_t[0], undist_t[1], 1.0], dtype=np.float64)
                except cv2.error:
                    target_ray_cam = None

        rec = _FrameRecord(
            pan_deg=float(frame.pan_deg),
            tilt_deg=float(frame.tilt_deg),
            views=views,
            target_ray_cam=target_ray_cam,
            key=tuple(sorted(views.keys())),
        )
        if len(self._frames) >= self._max_frames:
            # Prefer keeping co-visible multi-tag views over single-tag duplicates.
            drop_idx = next((idx for idx, existing in enumerate(self._frames) if len(existing.views) == 1), 0)
            self._frames.pop(drop_idx)
        self._frames.append(rec)
        return True

    def _select_keyframes(self, connected_ids: set[int], max_keyframes: int = 18) -> list[_FrameRecord]:
        buckets: dict[tuple[int, ...], list[_FrameRecord]] = {}
        for rec in self._frames:
            sub = tuple(sorted(tid for tid in rec.views if tid in connected_ids))
            if not sub:
                continue
            buckets.setdefault(sub, []).append(rec)
        multi_keys = sorted([k for k in buckets if len(k) >= 2], key=lambda k: (-len(k), k))
        single_keys = sorted([k for k in buckets if len(k) == 1])

        selected: list[_FrameRecord] = []
        # Evenly pick from multi-tag subsets first, then single-tag subsets.
        for key in [*multi_keys, *single_keys]:
            group = buckets[key]
            quota = max(1, min(len(group), 4 if len(key) >= 2 else 2))
            if quota >= len(group):
                chosen = group
            else:
                idxs = np.linspace(0, len(group) - 1, quota, dtype=int)
                chosen = [group[int(i)] for i in idxs]
            for item in chosen:
                selected.append(item)
                if len(selected) >= max_keyframes:
                    return selected
        return selected

    def _canonical_se2_align(
        self,
        tags_map: dict[int, np.ndarray],
        cam_center: np.ndarray,
    ) -> tuple[dict[int, np.ndarray], dict[int, tuple[float, float]], np.ndarray]:
        return _canonical_se2_align_cardinal(
            tags_map,
            cam_center,
            floor_z_m=self._floor_z_m,
            tank_radius_m=self._tank_radius_m,
            nominal_anchor_radius_m=self._nominal_anchor_radius_m,
        )

    def _register_isolated_tag(
        self,
        tid: int,
        mount_center: np.ndarray,
        servo_kin: ServoKinematics,
    ) -> np.ndarray | None:
        obs_frames: list[tuple[np.ndarray, np.ndarray]] = []
        est_poses: list[tuple[float, float, float]] = []
        for rec in self._frames:
            view = rec.views.get(tid)
            if view is None:
                continue
            wfc = servo_kin.predict_wfc(rec.pan_deg, rec.tilt_deg)
            rays_w = view.c_unit @ wfc.T
            if (rays_w[:, 2] >= -1e-4).any():
                continue
            scales = (self._floor_z_m - mount_center[2]) / rays_w[:, 2]
            w4 = mount_center + rays_w * scales[:, None]
            if not np.isfinite(w4).all():
                continue
            sides = [float(np.linalg.norm(w4[(k + 1) % 4] - w4[k])) for k in range(4)]
            mean_side = sum(sides) / 4.0
            if not (0.65 * self._tag_size_m <= mean_side <= 1.40 * self._tag_size_m):
                continue
            ctr = w4.mean(axis=0)
            if math.hypot(float(ctr[0]), float(ctr[1])) > self._tank_radius_m + 0.25:
                continue
            obs_x = 0.5 * ((w4[1] - w4[0]) + (w4[2] - w4[3]))
            if math.hypot(float(obs_x[0]), float(obs_x[1])) < 1e-6:
                continue
            yaw = math.atan2(float(obs_x[1]), float(obs_x[0]))
            est_poses.append((float(ctr[0]), float(ctr[1]), yaw))
            obs_frames.append((wfc, view.obs_px))

        if not obs_frames:
            return None

        init_pose = (
            float(np.median([p[0] for p in est_poses])),
            float(np.median([p[1] for p in est_poses])),
            _circular_median_rad([p[2] for p in est_poses]),
        )
        return _refine_tag_se2_lm(
            init_pose,
            obs_frames,
            mount_center,
            self._K,
            self._dist,
            tag_size_m=self._tag_size_m,
            floor_z_m=self._floor_z_m,
            max_rms_px=12.0,
        )

    def build(self) -> FrozenStaticMap | None:
        if len(self._frames) < 2:
            return None

        # Stage 2: Aggregate pairwise SE(2) relative transforms (disambiguating IPPE planar flips).
        pair_obs: dict[tuple[int, int], list[tuple[float, float, float]]] = {}
        disambig_ct: dict[tuple[int, int], list[np.ndarray]] = {}
        for rec_idx, rec in enumerate(self._frames):
            tids = sorted(rec.views.keys())
            if len(tids) < 2:
                continue
            for idx_a in range(len(tids)):
                for idx_b in range(idx_a + 1, len(tids)):
                    i, j = tids[idx_a], tids[idx_b]
                    vi, vj = rec.views[i], rec.views[j]
                    best_pair = _match_covisible_pair(i, j, vi, vj)
                    if best_pair is not None:
                        pair_obs.setdefault((i, j), []).append((best_pair.dx, best_pair.dy, best_pair.dyaw))
                        disambig_ct.setdefault((rec_idx, i), []).append(best_pair.ct_i)
                        disambig_ct.setdefault((rec_idx, j), []).append(best_pair.ct_j)

        if not pair_obs:
            return None

        # Build symmetric adjacency list with MAD distance-outlier filtering on aggregated SE(2) edges.
        agg_edges: dict[tuple[int, int], tuple[float, float, float, int]] = {}
        for (i, j), vals in pair_obs.items():
            use_vals = vals
            if len(vals) >= 4:
                dists = [math.hypot(v[0], v[1]) for v in vals]
                d_med = float(np.median(dists))
                mad = float(np.median([abs(d - d_med) for d in dists]))
                tol = max(0.035, 2.5 * 1.4826 * mad)
                inliers = [v for v, d in zip(vals, dists) if abs(d - d_med) <= tol]
                if len(inliers) >= 2:
                    use_vals = inliers
            dx_m = float(np.median([v[0] for v in use_vals]))
            dy_m = float(np.median([v[1] for v in use_vals]))
            dyaw_m = _circular_median_rad([v[2] for v in use_vals])
            agg_edges[(i, j)] = (dx_m, dy_m, dyaw_m, len(use_vals))
        adj = _build_se2_adjacency(agg_edges)

        # Stage 3: BFS spanning tree from highest-degree seed tag.
        seed = max(adj.keys(), key=lambda tid: (len(adj[tid]), -tid))
        init_poses = _bfs_place_tags(adj, seed, (0.0, 0.0, 0.0))

        connected_ids = sorted(init_poses.keys())
        if len(connected_ids) < 2:
            return None

        # Stage 4: Initial fixed mount center C_fixed via median across frames (preferring disambiguated IPPE views).
        c_samples: list[np.ndarray] = []
        for rec_idx, rec in enumerate(self._frames):
            vis_conn = [tid for tid in rec.views if tid in init_poses]
            if len(vis_conn) >= 2:
                for tid in vis_conn:
                    x, y, yaw = init_poses[tid]
                    p_tag = np.array([x, y, self._floor_z_m], dtype=np.float64)
                    ct_list = disambig_ct.get((rec_idx, tid))
                    ct_use = np.median(np.vstack(ct_list), axis=0) if ct_list else rec.views[tid].c_t
                    c_samples.append(p_tag + _rot_z(yaw) @ ct_use)
        if not c_samples:
            for rec in self._frames:
                for tid, view in rec.views.items():
                    if tid in init_poses:
                        x, y, yaw = init_poses[tid]
                        p_tag = np.array([x, y, self._floor_z_m], dtype=np.float64)
                        c_samples.append(p_tag + _rot_z(yaw) @ view.c_t)
        c_init = np.median(np.vstack(c_samples), axis=0)
        if c_init[2] <= self._water_z_m:
            c_init[2] = max(self._water_z_m + 0.35, float(c_init[2]))

        # Stage 5: Variable-Projection Fixed-Mount Bundle Adjustment (pure NumPy LM).
        keyframes = self._select_keyframes(set(connected_ids), max_keyframes=18)
        opt_tags = [tid for tid in connected_ids if tid != seed]

        theta = np.zeros(3 + 3 * len(opt_tags), dtype=np.float64)
        theta[0:3] = c_init
        for idx_t, tid in enumerate(opt_tags):
            theta[3 + idx_t * 3 : 6 + idx_t * 3] = init_poses[tid]

        def _unpack(th: np.ndarray) -> tuple[np.ndarray, dict[int, np.ndarray]]:
            cam_c = th[0:3]
            tags_w: dict[int, np.ndarray] = {
                seed: tag_corners_from_pose(*init_poses[seed], self._tag_size_m, self._floor_z_m)
            }
            for idx_t, tid in enumerate(opt_tags):
                cx_t, cy_t, yaw_t = th[3 + idx_t * 3 : 6 + idx_t * 3]
                tags_w[tid] = tag_corners_from_pose(cx_t, cy_t, yaw_t, self._tag_size_m, self._floor_z_m)
            return cam_c, tags_w

        def _residuals(th: np.ndarray, *, huber_delta: float = 3.0) -> tuple[np.ndarray, np.ndarray, list[np.ndarray | None]]:
            cam_c, tags_w = _unpack(th)
            raw_list: list[np.ndarray] = []
            w_list: list[np.ndarray] = []
            kf_rots: list[np.ndarray | None] = []
            for rec in keyframes:
                tids_k = [tid for tid in rec.key if tid in tags_w]
                if not tids_k:
                    kf_rots.append(None)
                    continue
                pts_k = np.vstack([tags_w[tid] for tid in tids_k])
                px_k = np.vstack([rec.views[tid].obs_px for tid in tids_k])
                rays_k = np.vstack([rec.views[tid].c_unit for tid in tids_k])
                wfc_k = wahba_rotation(cam_c, pts_k, rays_k)
                if wfc_k is None:
                    kf_rots.append(None)
                    raw_list.append(np.full(len(pts_k) * 2, 30.0, dtype=np.float64))
                    w_list.append(np.full(len(pts_k) * 2, 30.0, dtype=np.float64))
                    continue
                kf_rots.append(wfc_k)
                rot = wfc_k.T
                trans = -rot @ cam_c
                rv, _ = cv2.Rodrigues(rot)
                proj, _ = cv2.projectPoints(pts_k, rv, trans, self._K, self._dist)
                diff = (proj.reshape(-1, 2) - px_k).reshape(-1)
                raw_list.append(diff)
                abs_d = np.abs(diff)
                # IRLS Huber weighting sqrt(rho(r))
                scale = np.where(abs_d <= huber_delta, 1.0, np.sqrt(huber_delta / np.maximum(abs_d, 1e-9)))
                w_list.append(diff * scale)
            return np.concatenate(raw_list), np.concatenate(w_list), kf_rots

        raw_cur, res_cur, _ = _residuals(theta)
        cost_cur = float(np.dot(res_cur, res_cur))
        lam = 1e-2
        eps = 1e-5
        n_th = len(theta)

        for _ in range(25):
            jac = np.empty((len(res_cur), n_th), dtype=np.float64)
            for j in range(n_th):
                th_p = theta.copy()
                th_p[j] += eps
                _, res_p, _ = _residuals(th_p)
                jac[:, j] = (res_p - res_cur) / eps
            jtj = jac.T @ jac
            jtr = jac.T @ res_cur
            diag = np.maximum(np.diag(jtj), 1e-6)
            accepted = False
            for _try in range(6):
                a_mat = jtj + lam * np.diag(diag)
                try:
                    step = -np.linalg.solve(a_mat, jtr)
                except np.linalg.LinAlgError:
                    lam *= 10.0
                    continue
                cand = theta + step
                raw_cand, res_cand, _ = _residuals(cand)
                cost_cand = float(np.dot(res_cand, res_cand))
                if cost_cand < cost_cur:
                    theta = cand
                    raw_cur = raw_cand
                    res_cur = res_cand
                    cost_cur = cost_cand
                    lam = max(1e-6, lam * 0.3)
                    accepted = True
                    break
                lam *= 5.0
            if not accepted or float(np.linalg.norm(jtr)) < 1e-5:
                break

        c_opt, tags_opt = _unpack(theta)
        # Recompute RMS over 2D corner pixels.
        corner_err2 = np.sum(raw_cur.reshape(-1, 2) ** 2, axis=1)
        rms_px = float(np.sqrt(np.mean(corner_err2)))
        if not math.isfinite(rms_px) or rms_px > 12.0 or c_opt[2] <= self._water_z_m:
            return None

        # Stage 6: Pure SE(2) canonical alignment to tank center & E/W/S/N axes (no scaling!).
        aligned_tags, aligned_centers_xy, mount_center = self._canonical_se2_align(tags_opt, c_opt)
        if mount_center[2] <= self._water_z_m:
            return None

        # Stage 7: Recover aligned per-frame rotations via Wahba SVD and fit ServoKinematics.
        servo_samples: list[tuple[float, float, np.ndarray]] = []
        for rec in self._frames:
            tids_k = [tid for tid in rec.key if tid in aligned_tags]
            if not tids_k:
                continue
            pts_k = np.vstack([aligned_tags[tid] for tid in tids_k])
            rays_k = np.vstack([rec.views[tid].c_unit for tid in tids_k])
            wfc_k = wahba_rotation(mount_center, pts_k, rays_k)
            if wfc_k is not None:
                servo_samples.append((rec.pan_deg, rec.tilt_deg, wfc_k))

        servo_kin = fit_servo_kinematics(servo_samples)

        # Stage 7.5: Register isolated (never co-visible) floor tags via ServoKinematics + LM refinement.
        isolated_ids: list[int] = []
        if servo_kin is not None and servo_kin.rms_deg <= 6.0:
            seen_all = sorted({tid for rec in self._frames for tid in rec.views})
            missing_conn = [tid for tid in seen_all if tid not in aligned_tags and tid in self._expected_ids]
            for tid in missing_conn:
                iso_pts = self._register_isolated_tag(tid, mount_center, servo_kin)
                if iso_pts is not None:
                    aligned_tags[tid] = iso_pts
                    ctr_i = iso_pts.mean(axis=0)
                    aligned_centers_xy[tid] = (round(float(ctr_i[0]), 4), round(float(ctr_i[1]), 4))
                    isolated_ids.append(tid)
            if isolated_ids:
                aligned_tags, aligned_centers_xy, mount_center = self._canonical_se2_align(aligned_tags, mount_center)
                if mount_center[2] <= self._water_z_m:
                    return None
                servo_samples = []
                for rec in self._frames:
                    tids_k = [tid for tid in rec.key if tid in aligned_tags]
                    if not tids_k:
                        continue
                    pts_k = np.vstack([aligned_tags[tid] for tid in tids_k])
                    rays_k = np.vstack([rec.views[tid].c_unit for tid in tids_k])
                    wfc_k = wahba_rotation(mount_center, pts_k, rays_k)
                    if wfc_k is not None:
                        servo_samples.append((rec.pan_deg, rec.tilt_deg, wfc_k))
                servo_kin = fit_servo_kinematics(servo_samples) or servo_kin

        # Stage 8: Collect multi-view static victim projections across all aligned tags.
        target_hits: list[np.ndarray] = []
        for rec in self._frames:
            if rec.target_ray_cam is None:
                continue
            tids_k = [tid for tid in rec.key if tid in aligned_tags]
            if not tids_k:
                continue
            pts_k = np.vstack([aligned_tags[tid] for tid in tids_k])
            rays_k = np.vstack([rec.views[tid].c_unit for tid in tids_k])
            wfc_k = wahba_rotation(mount_center, pts_k, rays_k)
            if wfc_k is None:
                continue
            ray_w = wfc_k @ rec.target_ray_cam
            if ray_w[2] < -1e-3 * float(np.linalg.norm(ray_w)):
                hit = mount_center + ((self._water_z_m - mount_center[2]) / ray_w[2]) * ray_w
                if np.isfinite(hit).all() and math.hypot(float(hit[0]), float(hit[1])) <= self._tank_radius_m + 0.08:
                    target_hits.append(hit[:2])

        frozen_target_xy: tuple[float, float] | None = None
        if target_hits:
            pts_t = np.vstack(target_hits)
            med_t = np.median(pts_t, axis=0)
            dists = np.linalg.norm(pts_t - med_t, axis=1)
            q75 = float(np.percentile(dists, 75))
            thresh = max(0.06, 1.5 * q75)
            inliers = pts_t[dists <= thresh]
            mean_t = np.mean(inliers, axis=0) if len(inliers) > 0 else med_t
            frozen_target_xy = (round(float(mean_t[0]), 4), round(float(mean_t[1]), 4))

        return FrozenStaticMap(
            world_tags=aligned_tags,
            tag_centers_xy=aligned_centers_xy,
            mount_center=mount_center,
            servo_kinematics=servo_kin,
            target_xy=frozen_target_xy,
            rms_px=round(rms_px, 2),
            mapped_ids=sorted(aligned_tags.keys()),
            co_visible_edges=sorted(pair_obs.keys()),
            isolated_registered_ids=tuple(sorted(isolated_ids)),
            frame_count=len(self._frames),
        )
