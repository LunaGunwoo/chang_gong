"""Persistent global world-coordinate mapping and kinematic state retention."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass

ANCHOR_LABELS: dict[int, str] = {
    1: "동 (+X)",
    2: "서 (-X)",
    3: "남 (-Y)",
    4: "북 (+Y)",
}


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _clamp_norm(vx: float, vy: float, max_mag: float) -> tuple[float, float]:
    mag = math.hypot(vx, vy)
    if mag <= max_mag or mag <= 1e-12:
        return vx, vy
    scale = max_mag / mag
    return vx * scale, vy * scale


@dataclass
class _EntityState:
    x_m: float
    y_m: float
    yaw_deg: float = 0.0
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    ax_mps2: float = 0.0
    ay_mps2: float = 0.0
    yaw_rate_dps: float = 0.0
    yaw_accel_dps2: float = 0.0

    last_obs_x_m: float = 0.0
    last_obs_y_m: float = 0.0
    last_obs_yaw_deg: float = 0.0
    last_obs_vx_mps: float = 0.0
    last_obs_vy_mps: float = 0.0
    last_obs_ax_mps2: float = 0.0
    last_obs_ay_mps2: float = 0.0
    last_obs_yaw_rate_dps: float = 0.0
    last_obs_yaw_accel_dps2: float = 0.0

    observed: bool = True
    last_seen_s: float = 0.0
    last_step_s: float = 0.0
    obs_count: int = 1
    det_conf: float | None = None
    pos_sigma_m: float = 0.015
    outlier_streak: int = 0
    outlier_x_m: float = 0.0
    outlier_y_m: float = 0.0


class GlobalWorldMap:
    """Thread-safe world coordinate map fusing live detections with drag-damped kinematic prediction."""

    def __init__(
        self,
        *,
        tank_radius_m: float = 0.60,
        anchor_world_xy: dict[int, tuple[float, float]] | None = None,
        drag_tau_s: float = 0.55,
        yaw_drag_tau_s: float = 0.35,
        target_static: bool = False,
    ) -> None:
        self._lock = threading.Lock()
        self._tank_radius_m = float(tank_radius_m)
        self._drag_tau_s = max(0.05, float(drag_tau_s))
        self._yaw_drag_tau_s = max(0.05, float(yaw_drag_tau_s))
        self._target_static = bool(target_static)
        self._map_frozen = False
        self._frozen_rms_px: float | None = None
        self._anchor_world_xy: dict[int, tuple[float, float]] = (
            {int(k): (float(v[0]), float(v[1])) for k, v in anchor_world_xy.items()}
            if anchor_world_xy
            else {}
        )
        self._anchors: dict[int, dict[str, object]] = {}
        self._boat: _EntityState | None = None
        self._target: _EntityState | None = None
        self._reset_anchors_locked()

    def _reset_anchors_locked(self) -> None:
        ids = sorted(set(ANCHOR_LABELS.keys()) | set(self._anchor_world_xy.keys()))
        self._anchors = {}
        for tid in ids:
            xy = self._anchor_world_xy.get(tid)
            self._anchors[tid] = {
                "id": tid,
                "label": ANCHOR_LABELS.get(tid, f"Tag {tid}"),
                "visible": False,
                "last_seen_s": None,
                "seen_count": 0,
                "world_xy_m": [round(xy[0], 4), round(xy[1], 4)] if xy is not None else None,
            }

    def reset(self) -> None:
        with self._lock:
            self._boat = None
            self._target = None
            self._map_frozen = False
            self._frozen_rms_px = None
            self._reset_anchors_locked()

    def set_frozen_static_map(self, frozen_map) -> None:
        """Apply calibrated static tag coordinates and optional static victim from Pose-Graph build."""
        now_s = time.monotonic()
        with self._lock:
            self._map_frozen = True
            self._frozen_rms_px = float(frozen_map.rms_px)
            self._anchor_world_xy = {
                int(tid): (float(xy[0]), float(xy[1]))
                for tid, xy in frozen_map.tag_centers_xy.items()
            }
            for tid, xy in self._anchor_world_xy.items():
                entry = self._anchors.get(tid)
                if entry is None:
                    entry = {
                        "id": tid,
                        "label": ANCHOR_LABELS.get(tid, f"Tag {tid}"),
                        "visible": False,
                        "last_seen_s": now_s,
                        "seen_count": 1,
                        "world_xy_m": [round(xy[0], 4), round(xy[1], 4)],
                    }
                    self._anchors[tid] = entry
                else:
                    entry["world_xy_m"] = [round(xy[0], 4), round(xy[1], 4)]
                    if entry["last_seen_s"] is None:
                        entry["last_seen_s"] = now_s
                        entry["seen_count"] = max(1, int(entry["seen_count"]))
            if frozen_map.target_xy is not None:
                tx, ty = float(frozen_map.target_xy[0]), float(frozen_map.target_xy[1])
                self._target = _EntityState(
                    x_m=tx,
                    y_m=ty,
                    last_obs_x_m=tx,
                    last_obs_y_m=ty,
                    observed=True,
                    last_seen_s=now_s,
                    last_step_s=now_s,
                    obs_count=max(3, self._target.obs_count if self._target else 3),
                    det_conf=self._target.det_conf if self._target else None,
                    pos_sigma_m=0.015,
                )

    def unfreeze_static_map(self) -> None:
        with self._lock:
            self._map_frozen = False
            self._frozen_rms_px = None

    @staticmethod
    def _is_valid_obs(obs: dict | None, *, require_yaw: bool) -> bool:
        if not isinstance(obs, dict):
            return False
        x = obs.get("x_m")
        y = obs.get("y_m")
        if not isinstance(x, (int, float)) or not isinstance(y, (int, float)):
            return False
        if not (math.isfinite(x) and math.isfinite(y)):
            return False
        if math.hypot(float(x), float(y)) > 1.2:
            return False
        if require_yaw:
            yaw = obs.get("yaw_deg")
            if not isinstance(yaw, (int, float)) or not math.isfinite(yaw):
                return False
        return True

    def _clamp_wall(self, x: float, y: float, vx: float, vy: float) -> tuple[float, float, float, float]:
        r = math.hypot(x, y)
        if r > self._tank_radius_m and r > 1e-12:
            nx, ny = x / r, y / r
            x = nx * self._tank_radius_m
            y = ny * self._tank_radius_m
            v_radial = vx * nx + vy * ny
            if v_radial > 0.0:
                vx -= v_radial * nx
                vy -= v_radial * ny
        return x, y, vx, vy

    def _update_entity(
        self,
        state: _EntityState | None,
        now_s: float,
        obs: dict | None,
        *,
        has_yaw: bool,
        max_speed: float,
        max_accel: float,
        vel_deadband: float = 0.025,
        accel_deadband: float = 0.05,
        pos_ema: float = 1.0,
        snap_dist_m: float = 0.04,
        det_conf: float | None = None,
        is_static: bool = False,
        drag_tau_s: float = 0.55,
    ) -> _EntityState | None:
        wild_obs_outlier = False
        if obs is not None and self._is_valid_obs(obs, require_yaw=has_yaw):
            ox_raw = float(obs["x_m"])
            oy_raw = float(obs["y_m"])
            if math.hypot(ox_raw, oy_raw) > self._tank_radius_m + 0.30:
                wild_obs_outlier = True

        if obs is not None and not wild_obs_outlier and self._is_valid_obs(obs, require_yaw=has_yaw):
            ox = float(obs["x_m"])
            oy = float(obs["y_m"])
            oyaw = _wrap_deg(float(obs["yaw_deg"])) if has_yaw else 0.0
            r_obs = math.hypot(ox, oy)
            clamped_wall = False
            wall_nx = wall_ny = 0.0
            if r_obs > self._tank_radius_m and r_obs > 1e-12:
                wall_nx, wall_ny = ox / r_obs, oy / r_obs
                inner_r = max(0.10, self._tank_radius_m - 0.02)
                ox = wall_nx * inner_r
                oy = wall_ny * inner_r
                clamped_wall = True
            if state is None:
                return _EntityState(
                    x_m=ox,
                    y_m=oy,
                    yaw_deg=oyaw,
                    last_obs_x_m=ox,
                    last_obs_y_m=oy,
                    last_obs_yaw_deg=oyaw,
                    observed=True,
                    last_seen_s=now_s,
                    last_step_s=now_s,
                    obs_count=1,
                    det_conf=det_conf,
                    pos_sigma_m=0.015,
                )

            if is_static:
                jump = math.hypot(ox - state.x_m, oy - state.y_m)
                if jump > 0.12 and state.obs_count >= 2:
                    if state.outlier_streak > 0 and math.hypot(ox - state.outlier_x_m, oy - state.outlier_y_m) <= 0.06:
                        streak = state.outlier_streak + 1
                    else:
                        streak = 1
                    if streak < 3:
                        state.outlier_streak = streak
                        state.outlier_x_m = ox
                        state.outlier_y_m = oy
                        state.observed = False
                        state.last_step_s = now_s
                        return state
                disp_x = 0.25 * ox + 0.75 * state.x_m
                disp_y = 0.25 * oy + 0.75 * state.y_m
                return _EntityState(
                    x_m=disp_x,
                    y_m=disp_y,
                    yaw_deg=0.0,
                    vx_mps=0.0,
                    vy_mps=0.0,
                    ax_mps2=0.0,
                    ay_mps2=0.0,
                    last_obs_x_m=ox,
                    last_obs_y_m=oy,
                    last_obs_yaw_deg=0.0,
                    observed=True,
                    last_seen_s=now_s,
                    last_step_s=now_s,
                    obs_count=state.obs_count + 1,
                    det_conf=det_conf if det_conf is not None else state.det_conf,
                    pos_sigma_m=max(0.012, min(0.04, state.pos_sigma_m * 0.85)),
                )

            dt = now_s - state.last_seen_s
            new_obs_count = state.obs_count + 1
            vx = state.last_obs_vx_mps
            vy = state.last_obs_vy_mps
            ax = state.last_obs_ax_mps2
            ay = state.last_obs_ay_mps2
            yaw_rate = state.last_obs_yaw_rate_dps
            yaw_accel = state.last_obs_yaw_accel_dps2

            if pos_ema < 1.0 and math.hypot(ox - state.x_m, oy - state.y_m) < snap_dist_m:
                disp_x = pos_ema * ox + (1.0 - pos_ema) * state.x_m
                disp_y = pos_ema * oy + (1.0 - pos_ema) * state.y_m
            else:
                disp_x, disp_y = ox, oy

            if dt > 8.0:
                vx = vy = ax = ay = 0.0
                yaw_rate = yaw_accel = 0.0
            elif 0.025 <= dt <= 8.0:
                vx_meas = (ox - state.last_obs_x_m) / dt
                vy_meas = (oy - state.last_obs_y_m) / dt
                if math.hypot(vx_meas, vy_meas) <= max_speed:
                    alpha_v = 1.0 if state.obs_count == 1 else 0.55
                    vx = alpha_v * vx_meas + (1.0 - alpha_v) * state.last_obs_vx_mps
                    vy = alpha_v * vy_meas + (1.0 - alpha_v) * state.last_obs_vy_mps
                    if math.hypot(vx, vy) < vel_deadband:
                        vx = vy = 0.0
                    if state.obs_count >= 2 and dt <= 1.5:
                        ax_meas = (vx - state.last_obs_vx_mps) / dt
                        ay_meas = (vy - state.last_obs_vy_mps) / dt
                        ax_meas, ay_meas = _clamp_norm(ax_meas, ay_meas, max_accel)
                        alpha_a = 1.0 if state.obs_count == 2 else 0.40
                        ax = alpha_a * ax_meas + (1.0 - alpha_a) * state.last_obs_ax_mps2
                        ay = alpha_a * ay_meas + (1.0 - alpha_a) * state.last_obs_ay_mps2
                        ax, ay = _clamp_norm(ax, ay, max_accel)
                        if math.hypot(ax, ay) < accel_deadband:
                            ax = ay = 0.0

                if has_yaw:
                    rate_meas = _wrap_deg(oyaw - state.last_obs_yaw_deg) / dt
                    rate_meas = max(-360.0, min(360.0, rate_meas))
                    alpha_v = 1.0 if state.obs_count == 1 else 0.55
                    yaw_rate = alpha_v * rate_meas + (1.0 - alpha_v) * state.last_obs_yaw_rate_dps
                    yaw_rate = max(-360.0, min(360.0, yaw_rate))
                    if abs(yaw_rate) < 1.5:
                        yaw_rate = 0.0
                    if state.obs_count >= 2 and dt <= 1.5:
                        accel_meas = (yaw_rate - state.last_obs_yaw_rate_dps) / dt
                        accel_meas = max(-360.0, min(360.0, accel_meas))
                        alpha_a = 1.0 if state.obs_count == 2 else 0.40
                        yaw_accel = alpha_a * accel_meas + (1.0 - alpha_a) * state.last_obs_yaw_accel_dps2
                        yaw_accel = max(-360.0, min(360.0, yaw_accel))
                        if abs(yaw_accel) < 3.0:
                            yaw_accel = 0.0

            if clamped_wall:
                v_rad = vx * wall_nx + vy * wall_ny
                if v_rad > 0.0:
                    vx -= v_rad * wall_nx
                    vy -= v_rad * wall_ny
                a_rad = ax * wall_nx + ay * wall_ny
                if a_rad > 0.0:
                    ax -= a_rad * wall_nx
                    ay -= a_rad * wall_ny

            return _EntityState(
                x_m=disp_x,
                y_m=disp_y,
                yaw_deg=oyaw,
                vx_mps=vx,
                vy_mps=vy,
                ax_mps2=ax,
                ay_mps2=ay,
                yaw_rate_dps=yaw_rate,
                yaw_accel_dps2=yaw_accel,
                last_obs_x_m=ox,
                last_obs_y_m=oy,
                last_obs_yaw_deg=oyaw,
                last_obs_vx_mps=vx,
                last_obs_vy_mps=vy,
                last_obs_ax_mps2=ax,
                last_obs_ay_mps2=ay,
                last_obs_yaw_rate_dps=yaw_rate,
                last_obs_yaw_accel_dps2=yaw_accel,
                observed=True,
                last_seen_s=now_s,
                last_step_s=now_s,
                obs_count=new_obs_count,
                det_conf=det_conf if det_conf is not None else state.det_conf,
                pos_sigma_m=0.015,
            )

        if state is None:
            return None

        state.observed = False
        dt = max(0.0, min(0.5, now_s - state.last_step_s))
        if dt > 0.0:
            if is_static:
                state.vx_mps = 0.0
                state.vy_mps = 0.0
                state.ax_mps2 = 0.0
                state.ay_mps2 = 0.0
                state.pos_sigma_m = min(0.06, state.pos_sigma_m + 0.002 * dt)
            else:
                decay = math.exp(-dt / max(0.05, drag_tau_s))
                vx_next = state.vx_mps * decay
                vy_next = state.vy_mps * decay
                if math.hypot(vx_next, vy_next) < 0.008:
                    vx_next = 0.0
                    vy_next = 0.0
                x_next = state.x_m + 0.5 * (state.vx_mps + vx_next) * dt
                y_next = state.y_m + 0.5 * (state.vy_mps + vy_next) * dt
                vx_next, vy_next = _clamp_norm(vx_next, vy_next, max_speed)
                x_next, y_next, vx_next, vy_next = self._clamp_wall(x_next, y_next, vx_next, vy_next)
                state.ax_mps2 = (vx_next - state.vx_mps) / dt
                state.ay_mps2 = (vy_next - state.vy_mps) / dt
                state.x_m = x_next
                state.y_m = y_next
                state.vx_mps = vx_next
                state.vy_mps = vy_next
                speed_now = math.hypot(vx_next, vy_next)
                state.pos_sigma_m = min(0.60, math.hypot(state.pos_sigma_m, (0.10 + 0.35 * speed_now) * dt))
                if has_yaw:
                    y_decay = math.exp(-dt / self._yaw_drag_tau_s)
                    rate_next = max(-360.0, min(360.0, state.yaw_rate_dps * y_decay))
                    if abs(rate_next) < 1.0:
                        rate_next = 0.0
                    state.yaw_deg = _wrap_deg(state.yaw_deg + 0.5 * (state.yaw_rate_dps + rate_next) * dt)
                    state.yaw_accel_dps2 = (rate_next - state.yaw_rate_dps) / dt
                    state.yaw_rate_dps = rate_next
        state.last_step_s = now_s
        return state

    def update(
        self,
        now_s: float,
        *,
        visible_anchors: list[int],
        boat_obs: dict | None,
        target_obs: dict | None,
        target_conf: float | None = None,
        projection_valid: bool = True,
    ) -> dict[str, object]:
        now_s = float(now_s)
        visible_set = {int(tid) for tid in visible_anchors}
        with self._lock:
            for tid, entry in self._anchors.items():
                is_vis = tid in visible_set
                entry["visible"] = is_vis
                if is_vis:
                    entry["last_seen_s"] = now_s
                    entry["seen_count"] = int(entry["seen_count"]) + 1

            self._boat = self._update_entity(
                self._boat,
                now_s,
                boat_obs if projection_valid else None,
                has_yaw=True,
                max_speed=1.5,
                max_accel=1.5,
                vel_deadband=0.025,
                accel_deadband=0.05,
                pos_ema=1.0,
                is_static=False,
                drag_tau_s=self._drag_tau_s,
            )
            self._target = self._update_entity(
                self._target,
                now_s,
                target_obs if projection_valid else None,
                has_yaw=False,
                max_speed=0.8,
                max_accel=0.6,
                vel_deadband=0.04,
                accel_deadband=0.08,
                pos_ema=0.55,
                snap_dist_m=0.04,
                det_conf=target_conf,
                is_static=self._target_static or self._map_frozen,
                drag_tau_s=0.45,
            )
            return self._snapshot_locked(now_s)

    def snapshot(self, now_s: float | None = None) -> dict[str, object]:
        t = time.monotonic() if now_s is None else float(now_s)
        with self._lock:
            return self._snapshot_locked(t)

    @staticmethod
    def _serialize_entity(state: _EntityState | None, now_s: float, *, has_yaw: bool) -> dict[str, object] | None:
        if state is None:
            return None
        age_s = max(0.0, now_s - state.last_seen_s)
        payload: dict[str, object] = {
            "x_m": round(state.x_m, 4),
            "y_m": round(state.y_m, 4),
            "vx_mps": round(state.vx_mps, 3),
            "vy_mps": round(state.vy_mps, 3),
            "ax_mps2": round(state.ax_mps2, 3),
            "ay_mps2": round(state.ay_mps2, 3),
            "speed_mps": round(math.hypot(state.vx_mps, state.vy_mps), 3),
            "last_obs_vx_mps": round(state.last_obs_vx_mps, 3),
            "last_obs_vy_mps": round(state.last_obs_vy_mps, 3),
            "last_obs_ax_mps2": round(state.last_obs_ax_mps2, 3),
            "last_obs_ay_mps2": round(state.last_obs_ay_mps2, 3),
            "observed": state.observed,
            "source": "observed" if state.observed else "predicted",
            "age_s": round(age_s, 2),
            "obs_count": state.obs_count,
            "pos_sigma_m": round(state.pos_sigma_m, 4),
        }
        if has_yaw:
            payload["yaw_deg"] = round(state.yaw_deg, 2)
            payload["yaw_rate_dps"] = round(state.yaw_rate_dps, 2)
            payload["yaw_accel_dps2"] = round(state.yaw_accel_dps2, 2)
            payload["last_obs_yaw_rate_dps"] = round(state.last_obs_yaw_rate_dps, 2)
            payload["last_obs_yaw_accel_dps2"] = round(state.last_obs_yaw_accel_dps2, 2)
        else:
            payload["det_conf"] = round(float(state.det_conf), 3) if state.det_conf is not None else None
        return payload

    def _snapshot_locked(self, now_s: float) -> dict[str, object]:
        anchors_out: dict[str, dict[str, object]] = {}
        mapped_anchors: list[int] = []
        for tid in sorted(self._anchors):
            entry = self._anchors[tid]
            last_seen = entry["last_seen_s"]
            mapped = last_seen is not None
            if mapped:
                mapped_anchors.append(tid)
            anchors_out[str(tid)] = {
                "id": tid,
                "label": entry["label"],
                "visible": bool(entry["visible"]),
                "mapped": mapped,
                "age_s": round(max(0.0, now_s - float(last_seen)), 2) if last_seen is not None else None,
                "seen_count": int(entry["seen_count"]),
                "world_xy_m": entry["world_xy_m"],
            }
        total = max(1, len(self._anchors))
        return {
            "tank_radius_m": self._tank_radius_m,
            "map_frozen": self._map_frozen,
            "static_map_rms_px": round(self._frozen_rms_px, 2) if self._frozen_rms_px is not None else None,
            "mapped_anchors": mapped_anchors,
            "coverage_pct": round(100.0 * len(mapped_anchors) / total),
            "anchors": anchors_out,
            "boat": self._serialize_entity(self._boat, now_s, has_yaw=True),
            "target": self._serialize_entity(self._target, now_s, has_yaw=False),
        }
