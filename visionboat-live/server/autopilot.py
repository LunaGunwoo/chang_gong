"""Server-side 20Hz velocity-aware non-colliding marine guidance and autopilot loop."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, replace
from typing import Any

RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def wrap_angle_deg(deg: float) -> float:
    wrapped = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


@dataclass
class AutopilotConfig:
    stop_dist_m: float = 0.24
    slow_dist_m: float = 0.38
    turn_threshold_deg: float = 35.0
    kp: float = 0.85
    ki: float = 0.12
    kd: float = 0.14
    max_integral_deg: float = 12.0
    deadband_deg: float = 4.0
    max_rudder_deg: float = 35.0
    min_forward_pct: int = 70
    cruise_forward_pct: int = 70
    min_reverse_pct: int = 70
    reverse_supported: bool = True
    pulse_mode: bool = True
    pulse_period_ms: float = 480.0
    tank_radius_m: float = 0.60
    wall_warn_radius_m: float = 0.43
    wall_escape_radius_m: float = 0.50
    max_loss_hold_ms: float = 1500.0
    drag_tau_s: float = 0.55
    latency_s: float = 0.09
    min_burst_on_ms: float = 220.0
    coast_margin_m: float = 0.03
    brake_overshoot_m: float = 0.05
    brake_min_speed_mps: float = 0.14
    reverse_decel_mps2: float = 0.65
    direction_change_delay_ms: float = 500.0
    arrive_max_speed_mps: float = 0.05
    arrive_hold_ms: float = 350.0
    max_vision_age_ms: float = 800.0
    max_pos_sigma_m: float = 0.08


@dataclass
class GuidanceState:
    phase: str = "IDLE"
    lost_since_ms: float | None = None
    prev_yaw_deg: float | None = None
    prev_yaw_ms: float | None = None
    integral_deg_sec: float = 0.0
    wall_escape_until_ms: float | None = None
    last_rudder_deg: float = 0.0
    prev_x: float | None = None
    prev_y: float | None = None
    prev_pos_ms: float | None = None
    neutral_since_ms: float | None = None
    last_throttle_dir: int = 0
    brake_until_ms: float | None = None
    arrived_since_ms: float | None = None


def _advance_neutral(prev_state: GuidanceState, throttle_pct: int, now_ms: float) -> tuple[float | None, int]:
    if throttle_pct != 0:
        return None, (1 if throttle_pct > 0 else -1)
    return (prev_state.neutral_since_ms if prev_state.neutral_since_ms is not None else now_ms), prev_state.last_throttle_dir


def compute_marine_guidance(
    boat: dict[str, Any] | None,
    target: dict[str, Any] | None,
    now_ms: float,
    prev_state: GuidanceState,
    cfg: AutopilotConfig | None = None,
) -> dict[str, Any]:
    """Compute velocity-aware Burst-and-Coast + conditional active reverse brake command."""
    cfg = cfg or AutopilotConfig()

    pose_invalid = (
        boat is None
        or target is None
        or not isinstance(boat.get("x_m"), (int, float))
        or not isinstance(boat.get("y_m"), (int, float))
        or not isinstance(boat.get("yaw_deg"), (int, float))
        or not isinstance(target.get("x_m"), (int, float))
        or not isinstance(target.get("y_m"), (int, float))
        or not (
            math.isfinite(float(boat["x_m"]))
            and math.isfinite(float(boat["y_m"]))
            and math.isfinite(float(boat["yaw_deg"]))
            and math.isfinite(float(target["x_m"]))
            and math.isfinite(float(target["y_m"]))
        )
        or boat.get("pose_source") in ("imu_fallback", "waiting", "stale")
        or (boat.get("vision_age_ms") is not None and float(boat["vision_age_ms"]) > cfg.max_vision_age_ms)
        or (boat.get("pos_sigma_m") is not None and float(boat["pos_sigma_m"]) > cfg.max_pos_sigma_m)
    )

    if pose_invalid or boat is None or target is None:
        lost_since = prev_state.lost_since_ms if prev_state.lost_since_ms is not None else now_ms
        lost_elapsed = max(0.0, now_ms - lost_since)
        should_disengage = lost_elapsed >= cfg.max_loss_hold_ms
        neutral_since, last_dir = _advance_neutral(prev_state, 0, now_ms)
        src = boat.get("pose_source") if boat else None
        sigma = boat.get("pos_sigma_m") if boat else None
        if src == "imu_fallback":
            reason = "추측(imu_fallback) 구간 진입 — 안전 정지 대기"
        elif sigma is not None and float(sigma) > cfg.max_pos_sigma_m:
            reason = f"위치 불확실성 초과(σ={float(sigma):.2f}m) — 안전 정지"
        elif should_disengage:
            reason = "보트/목표 관측 유실(1.5초 초과)로 정지"
        else:
            reason = "관측 대기 중 (중립 유지)"
        return {
            "throttle_pct": 0,
            "rudder_deg": 0,
            "phase": "LOST_HOLD",
            "distance_m": None,
            "remaining_dist_m": None,
            "closing_speed_mps": 0.0,
            "coast_dist_m": 0.0,
            "heading_err_deg": None,
            "desired_yaw_deg": None,
            "duty_ratio": 0.0,
            "should_disengage": should_disengage,
            "reason": reason,
            "next_state": GuidanceState(
                phase="LOST_HOLD",
                lost_since_ms=lost_since,
                prev_yaw_deg=prev_state.prev_yaw_deg,
                prev_yaw_ms=prev_state.prev_yaw_ms,
                integral_deg_sec=0.0,
                wall_escape_until_ms=None,
                last_rudder_deg=0.0,
                prev_x=prev_state.prev_x,
                prev_y=prev_state.prev_y,
                prev_pos_ms=prev_state.prev_pos_ms,
                neutral_since_ms=neutral_since,
                last_throttle_dir=last_dir,
                brake_until_ms=None,
            ),
        }

    bx, by, byaw = float(boat["x_m"]), float(boat["y_m"]), float(boat["yaw_deg"])
    tx, ty = float(target["x_m"]), float(target["y_m"])
    dx, dy = tx - bx, ty - by
    dist = math.hypot(dx, dy)
    ux = dx / dist if dist > 1e-6 else math.cos(byaw * DEG2RAD)
    uy = dy / dist if dist > 1e-6 else math.sin(byaw * DEG2RAD)

    vx_in, vy_in = boat.get("vx_mps"), boat.get("vy_mps")
    has_explicit_vel = False
    if isinstance(vx_in, (int, float)) and isinstance(vy_in, (int, float)) and math.isfinite(vx_in) and math.isfinite(vy_in):
        vx, vy = _clamp(float(vx_in), -1.5, 1.5), _clamp(float(vy_in), -1.5, 1.5)
        has_explicit_vel = True
    elif prev_state.prev_x is not None and prev_state.prev_y is not None and prev_state.prev_pos_ms is not None:
        dt_p = (now_ms - prev_state.prev_pos_ms) / 1000.0
        if 0.02 <= dt_p <= 0.8:
            vx = _clamp((bx - prev_state.prev_x) / dt_p, -1.5, 1.5)
            vy = _clamp((by - prev_state.prev_y) / dt_p, -1.5, 1.5)
        else:
            vx = vy = 0.0
    elif isinstance(boat.get("speed_mps"), (int, float)) and math.isfinite(float(boat["speed_mps"])):
        spd = _clamp(float(boat["speed_mps"]), 0.0, 1.5)
        vx, vy = spd * math.cos(byaw * DEG2RAD), spd * math.sin(byaw * DEG2RAD)
        has_explicit_vel = True
    else:
        vx = vy = 0.0

    v_close = max(0.0, vx * ux + vy * uy)
    d_rem = dist - cfg.stop_dist_m
    d_coast = v_close * (cfg.latency_s + cfg.drag_tau_s)
    min_fwd = int(round(_clamp(cfg.min_forward_pct, 1, 100)))
    cruise_fwd = int(round(_clamp(cfg.cruise_forward_pct, min_fwd, 100)))
    min_rev = int(round(_clamp(cfg.min_reverse_pct, 1, 100)))

    # 1. Soft-stop arrival check
    if dist <= cfg.stop_dist_m:
        neutral_since, last_dir = _advance_neutral(prev_state, 0, now_ms)
        if not has_explicit_vel or v_close <= cfg.arrive_max_speed_mps:
            if has_explicit_vel and cfg.arrive_hold_ms > 0.0:
                since = prev_state.arrived_since_ms if prev_state.arrived_since_ms is not None else now_ms
                held_ms = max(0.0, now_ms - since)
                if held_ms < cfg.arrive_hold_ms:
                    return {
                        "throttle_pct": 0,
                        "rudder_deg": 0,
                        "phase": "DECEL_COAST",
                        "distance_m": round(dist, 4),
                        "remaining_dist_m": round(max(0.0, d_rem), 4),
                        "closing_speed_mps": round(v_close, 3),
                        "coast_dist_m": round(d_coast, 3),
                        "heading_err_deg": 0.0,
                        "desired_yaw_deg": round(byaw, 1),
                        "duty_ratio": 0.0,
                        "should_disengage": False,
                        "reason": f"정지 안정화 확인 중 ({int(round(held_ms))}/{int(round(cfg.arrive_hold_ms))}ms)",
                        "next_state": GuidanceState(
                            phase="DECEL_COAST",
                            prev_yaw_deg=byaw,
                            prev_yaw_ms=now_ms,
                            prev_x=bx,
                            prev_y=by,
                            prev_pos_ms=now_ms,
                            neutral_since_ms=neutral_since,
                            last_throttle_dir=last_dir,
                            arrived_since_ms=since,
                        ),
                    }
            return {
                "throttle_pct": 0,
                "rudder_deg": 0,
                "phase": "ARRIVED",
                "distance_m": round(dist, 4),
                "remaining_dist_m": round(max(0.0, d_rem), 4),
                "closing_speed_mps": round(v_close, 3),
                "coast_dist_m": round(d_coast, 3),
                "heading_err_deg": 0.0,
                "desired_yaw_deg": round(byaw, 1),
                "duty_ratio": 0.0,
                "should_disengage": True,
                "reason": f"안전 이격반경({cfg.stop_dist_m:.2f}m) 정지 완료",
                "next_state": GuidanceState(
                    phase="ARRIVED",
                    prev_yaw_deg=byaw,
                    prev_yaw_ms=now_ms,
                    prev_x=bx,
                    prev_y=by,
                    prev_pos_ms=now_ms,
                    neutral_since_ms=neutral_since,
                    last_throttle_dir=last_dir,
                    arrived_since_ms=prev_state.arrived_since_ms if prev_state.arrived_since_ms is not None else now_ms,
                ),
            }
        return {
            "throttle_pct": 0,
            "rudder_deg": 0,
            "phase": "DECEL_COAST",
            "distance_m": round(dist, 4),
            "remaining_dist_m": round(d_rem, 4),
            "closing_speed_mps": round(v_close, 3),
            "coast_dist_m": round(d_coast, 3),
            "heading_err_deg": 0.0,
            "desired_yaw_deg": round(byaw, 1),
            "duty_ratio": 0.0,
            "should_disengage": False,
            "reason": f"도착 반경 내 잔여속도 감쇠 중 (v={v_close:.2f}m/s)",
            "next_state": GuidanceState(
                phase="DECEL_COAST",
                prev_yaw_deg=byaw,
                prev_yaw_ms=now_ms,
                prev_x=bx,
                prev_y=by,
                prev_pos_ms=now_ms,
                neutral_since_ms=neutral_since,
                last_throttle_dir=last_dir,
            ),
        }

    desired_rad = math.atan2(dy, dx)
    desired_yaw_deg = desired_rad * RAD2DEG
    heading_err_deg = wrap_angle_deg(desired_yaw_deg - byaw)

    r = math.hypot(bx, by)
    yaw_rad = byaw * DEG2RAD
    outward_dot = (math.cos(yaw_rad) * (bx / r) + math.sin(yaw_rad) * (by / r)) if r > 1e-6 else 0.0
    continuing_escape = prev_state.wall_escape_until_ms is not None and now_ms < prev_state.wall_escape_until_ms
    trigger_escape = r >= cfg.wall_escape_radius_m and outward_dot > 0.35

    # Tank wall escape takes priority over collision-guard braking.
    if cfg.reverse_supported and (continuing_escape or trigger_escape):
        neutral_elapsed = (
            cfg.direction_change_delay_ms
            if prev_state.last_throttle_dir <= 0
            else (max(0.0, now_ms - prev_state.neutral_since_ms) if prev_state.neutral_since_ms is not None else 0.0)
        )
        ready_rev = continuing_escape or neutral_elapsed >= cfg.direction_change_delay_ms
        cmd_thr = -min_rev if ready_rev else 0
        escape_until = (
            prev_state.wall_escape_until_ms
            if continuing_escape
            else ((now_ms + 950.0) if ready_rev else None)
        )
        inward_yaw = math.atan2(-by, -bx) * RAD2DEG if r > 1e-6 else wrap_angle_deg(byaw + 180.0)
        inward_err = wrap_angle_deg(inward_yaw - byaw)
        rev_rudder = int(round(cfg.max_rudder_deg if inward_err == 0 else (-math.copysign(cfg.max_rudder_deg, inward_err))))
        neutral_since, last_dir = _advance_neutral(prev_state, cmd_thr, now_ms)
        return {
            "throttle_pct": cmd_thr,
            "rudder_deg": rev_rudder,
            "phase": "WALL_ESCAPE",
            "distance_m": round(dist, 4),
            "remaining_dist_m": round(d_rem, 4),
            "closing_speed_mps": round(v_close, 3),
            "coast_dist_m": round(d_coast, 3),
            "heading_err_deg": round(heading_err_deg, 1),
            "desired_yaw_deg": round(desired_yaw_deg, 1),
            "duty_ratio": 1.0 if cmd_thr < 0 else 0.0,
            "should_disengage": False,
            "reason": f"수조 벽(r={r:.2f}m) 안전 후진 탈출 중",
            "next_state": GuidanceState(
                phase="WALL_ESCAPE",
                prev_yaw_deg=byaw,
                prev_yaw_ms=now_ms,
                wall_escape_until_ms=escape_until,
                last_rudder_deg=float(rev_rudder),
                prev_x=bx,
                prev_y=by,
                prev_pos_ms=now_ms,
                neutral_since_ms=neutral_since,
                last_throttle_dir=last_dir,
            ),
        }

    # 2. Collision-guard reverse brake if coasting distance overshoots safety standoff
    continuing_brake = (
        cfg.reverse_supported
        and prev_state.brake_until_ms is not None
        and now_ms < prev_state.brake_until_ms
        and v_close > 0.04
    )
    trigger_brake = (
        cfg.reverse_supported
        and v_close >= cfg.brake_min_speed_mps
        and d_coast > d_rem + cfg.brake_overshoot_m
    )
    if continuing_brake or trigger_brake:
        neutral_elapsed = (
            cfg.direction_change_delay_ms
            if prev_state.last_throttle_dir <= 0
            else (max(0.0, now_ms - prev_state.neutral_since_ms) if prev_state.neutral_since_ms is not None else 0.0)
        )
        if continuing_brake or neutral_elapsed >= cfg.direction_change_delay_ms:
            dur_ms = int(round(_clamp((v_close / max(0.2, cfg.reverse_decel_mps2)) * 1000.0, 180.0, 320.0)))
            brake_until = prev_state.brake_until_ms if prev_state.brake_until_ms is not None else (now_ms + dur_ms)
            neutral_since, last_dir = _advance_neutral(prev_state, -min_rev, now_ms)
            return {
                "throttle_pct": -min_rev,
                "rudder_deg": 0,
                "phase": "ACTIVE_BRAKE",
                "distance_m": round(dist, 4),
                "remaining_dist_m": round(d_rem, 4),
                "closing_speed_mps": round(v_close, 3),
                "coast_dist_m": round(d_coast, 3),
                "heading_err_deg": 0.0,
                "desired_yaw_deg": round(byaw, 1),
                "duty_ratio": 1.0,
                "should_disengage": False,
                "reason": f"충돌 예측(활주 {d_coast:.2f}m > 여유 {max(0.0, d_rem):.2f}m) — 단발 역추진 제동",
                "next_state": GuidanceState(
                    phase="ACTIVE_BRAKE",
                    prev_yaw_deg=byaw,
                    prev_yaw_ms=now_ms,
                    prev_x=bx,
                    prev_y=by,
                    prev_pos_ms=now_ms,
                    neutral_since_ms=neutral_since,
                    last_throttle_dir=last_dir,
                    brake_until_ms=brake_until,
                ),
            }
        neutral_since, last_dir = _advance_neutral(prev_state, 0, now_ms)
        return {
            "throttle_pct": 0,
            "rudder_deg": 0,
            "phase": "DECEL_COAST",
            "distance_m": round(dist, 4),
            "remaining_dist_m": round(d_rem, 4),
            "closing_speed_mps": round(v_close, 3),
            "coast_dist_m": round(d_coast, 3),
            "heading_err_deg": 0.0,
            "desired_yaw_deg": round(byaw, 1),
            "duty_ratio": 0.0,
            "should_disengage": False,
            "reason": f"역추진 제동 전 중립 대기 ({int(round(neutral_elapsed))}/{int(cfg.direction_change_delay_ms)}ms)",
            "next_state": GuidanceState(
                phase="DECEL_COAST",
                prev_yaw_deg=byaw,
                prev_yaw_ms=now_ms,
                prev_x=bx,
                prev_y=by,
                prev_pos_ms=now_ms,
                neutral_since_ms=neutral_since,
                last_throttle_dir=last_dir,
            ),
        }

    # 3. Yaw rate & wall steering blend
    yaw_rate_dps = 0.0
    yr_in = boat.get("yaw_rate_dps")
    if isinstance(yr_in, (int, float)) and math.isfinite(float(yr_in)):
        yaw_rate_dps = _clamp(float(yr_in), -180.0, 180.0)
    elif prev_state.prev_yaw_deg is not None and prev_state.prev_yaw_ms is not None:
        dt_y = (now_ms - prev_state.prev_yaw_ms) / 1000.0
        if 0.015 <= dt_y <= 0.6:
            yaw_rate_dps = _clamp(wrap_angle_deg(byaw - prev_state.prev_yaw_deg) / dt_y, -180.0, 180.0)

    eff_err = heading_err_deg
    wall_steering = False
    if r >= cfg.wall_warn_radius_m and outward_dot > 0.25 and r > 1e-6:
        wall_steering = True
        urx, ury = bx / r, by / r
        t1x, t1y = -ury, urx
        d1 = t1x * math.cos(desired_rad) + t1y * math.sin(desired_rad)
        h1 = t1x * math.cos(yaw_rad) + t1y * math.sin(yaw_rad)
        score1 = d1 if abs(d1) > 0.05 else h1
        sign = 1.0 if score1 >= 0.0 else -1.0
        safe_x = sign * t1x - 0.65 * urx
        safe_y = sign * t1y - 0.65 * ury
        safe_len = math.hypot(safe_x, safe_y) or 1.0
        blend = _clamp((r - cfg.wall_warn_radius_m) / max(0.02, cfg.wall_escape_radius_m - cfg.wall_warn_radius_m), 0.25, 1.0)
        b_x = math.cos(desired_rad) * (1.0 - blend) + (safe_x / safe_len) * blend
        b_y = math.sin(desired_rad) * (1.0 - blend) + (safe_y / safe_len) * blend
        eff_err = wrap_angle_deg(math.atan2(b_y, b_x) * RAD2DEG - byaw)

    raw_dt = (now_ms - prev_state.prev_yaw_ms) / 1000.0 if prev_state.prev_yaw_ms is not None else 0.0
    dt_sec = raw_dt if 0.01 <= raw_dt <= 0.6 else 0.0
    next_int = prev_state.integral_deg_sec
    if cfg.ki <= 0 or cfg.max_integral_deg <= 0:
        next_int = 0.0
    elif abs(eff_err) <= cfg.deadband_deg:
        next_int = prev_state.integral_deg_sec * 0.92
    elif abs(eff_err) <= 45.0:
        max_int = cfg.max_integral_deg / cfg.ki
        next_int = _clamp(prev_state.integral_deg_sec + eff_err * dt_sec, -max_int, max_int)

    in_db = abs(eff_err) <= cfg.deadband_deg
    p_term = 0.0 if in_db else cfg.kp * eff_err
    i_term = _clamp(cfg.ki * next_int, -cfg.max_integral_deg, cfg.max_integral_deg) if cfg.ki > 0 else 0.0
    d_term = -cfg.kd * yaw_rate_dps
    raw_rudder = p_term + i_term + d_term
    rudder_deg = (
        0
        if (in_db and abs(i_term) < 0.5 and abs(d_term) < 0.5)
        else int(round(_clamp(raw_rudder, -cfg.max_rudder_deg, cfg.max_rudder_deg)))
    )

    is_align = abs(eff_err) > cfg.turn_threshold_deg
    coast_cutoff = (not is_align) and (d_coast >= d_rem - cfg.coast_margin_m)

    if coast_cutoff:
        phase = "DECEL_COAST"
        duty_ratio = 0.0
        throttle_pct = 0
    elif is_align:
        phase = "ALIGN_TURN"
        duty_ratio = 0.5
        if not cfg.pulse_mode:
            throttle_pct = min_fwd
        else:
            period = max(200.0, cfg.pulse_period_ms)
            cyc = ((now_ms % period) + period) % period / period
            throttle_pct = min_fwd if cyc < duty_ratio else 0
    elif dist >= cfg.slow_dist_m:
        phase = "APPROACH"
        duty_ratio = 1.0
        throttle_pct = cruise_fwd
    else:
        phase = "DECEL_COAST"
        span = max(0.02, cfg.slow_dist_m - cfg.stop_dist_m)
        frac = _clamp((dist - cfg.stop_dist_m) / span, 0.0, 1.0)
        duty_ratio = 0.25 + frac * 0.55
        if not cfg.pulse_mode:
            throttle_pct = min_fwd
        else:
            base_period = max(200.0, cfg.pulse_period_ms)
            min_on = min(cfg.min_burst_on_ms, base_period)
            period = (
                base_period
                if duty_ratio * base_period >= min_on
                else float(round(_clamp(min_on / max(0.12, duty_ratio), base_period, 1400.0)))
            )
            on_ratio = _clamp(min_on / period if min_on > duty_ratio * period else duty_ratio, 0.0, 1.0)
            cyc = ((now_ms % period) + period) % period / period
            throttle_pct = min_fwd if cyc < on_ratio else 0

    neutral_since, last_dir = _advance_neutral(prev_state, throttle_pct, now_ms)
    if wall_steering:
        reason = f"수조 경계 내측 조향 유도 (r={r:.2f}m)"
    elif phase == "ALIGN_TURN":
        reason = f"선수 정렬 펄스 선회 (오차 {eff_err:.0f}°)"
    elif coast_cutoff:
        reason = f"관성 활주 감속 중 (여유 {d_rem:.2f}m · 예측활주 {d_coast:.2f}m)"
    elif phase == "DECEL_COAST":
        reason = f"감속 펄스 접근 (여유 {d_rem:.2f}m · 듀티 {int(round(duty_ratio * 100))}%)"
    else:
        reason = f"목표 순항 접근 ({dist:.2f}m · 속도 {v_close:.2f}m/s)"

    out_rudder = int(round(_clamp(rudder_deg, -20, 20))) if coast_cutoff else rudder_deg
    return {
        "throttle_pct": int(throttle_pct),
        "rudder_deg": int(out_rudder),
        "phase": phase,
        "distance_m": round(dist, 4),
        "remaining_dist_m": round(d_rem, 4),
        "closing_speed_mps": round(v_close, 3),
        "coast_dist_m": round(d_coast, 3),
        "heading_err_deg": round(heading_err_deg, 1),
        "desired_yaw_deg": round(desired_yaw_deg, 1),
        "duty_ratio": round(duty_ratio, 3),
        "should_disengage": False,
        "reason": reason,
        "next_state": GuidanceState(
            phase=phase,
            prev_yaw_deg=byaw,
            prev_yaw_ms=now_ms,
            integral_deg_sec=next_int,
            last_rudder_deg=float(out_rudder),
            prev_x=bx,
            prev_y=by,
            prev_pos_ms=now_ms,
            neutral_since_ms=neutral_since,
            last_throttle_dir=last_dir,
        ),
    }


class MarineAutopilot:
    """20Hz server-side autonomous approach & non-colliding soft-stop loop."""

    def __init__(self, app: Any) -> None:
        self.app = app
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._active = False
        self._session_id: str | None = None
        self._seq = 0
        self._config = AutopilotConfig()
        self._guidance_state = GuidanceState()
        self._last_output: dict[str, Any] | None = None
        self._last_error: str | None = None
        self._last_cmd_sent_s: float = 0.0
        self._last_cmd_tuple: tuple[int, float] | None = None

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            out = dict(self._last_output) if self._last_output is not None else None
            if out is not None:
                out.pop("next_state", None)
            return {
                "active": self._active,
                "phase": out["phase"] if out else self._guidance_state.phase,
                "stop_dist_m": self._config.stop_dist_m,
                "drag_tau_s": self._config.drag_tau_s,
                "arrive_hold_ms": self._config.arrive_hold_ms,
                "cruise_forward_pct": self._config.cruise_forward_pct,
                "seq": self._seq,
                "last_output": out,
                "error": self._last_error,
            }

    def on_external_stop(self) -> None:
        with self._lock:
            self._active = False
            self._session_id = None
            self._stop_event.set()

    def start(self, overrides: dict[str, Any] | None = None) -> dict[str, Any]:
        if self.app.boat is None:
            raise self.app._api_error(503, "not_configured")
        overrides = overrides or {}

        # Ensure any previous autopilot thread stops before starting a new session.
        self.stop(send_boat_stop=False)

        _st_code, status_body = self.app.boat_request("GET", "status", None)
        if status_body.get("state") == "fault":
            raise self.app._api_error(503, "fault")
        if status_body.get("state") == "armed":
            raise self.app._api_error(409, "already_armed")

        limits = status_body.get("limits", {})
        min_fwd = int(limits.get("min_throttle_pct", 70))
        max_fwd = int(limits.get("max_throttle_pct", 100))
        rev_sup = bool(limits.get("reverse_supported", False) and status_body.get("api_version") == "0.3.0")
        min_rev = int(limits.get("min_reverse_throttle_pct", min_fwd)) if rev_sup else min_fwd
        delay_ms = float(limits.get("direction_change_delay_ms", 500))

        cfg = AutopilotConfig(
            stop_dist_m=float(overrides.get("stop_dist_m", 0.24)),
            slow_dist_m=float(overrides.get("slow_dist_m", 0.38)),
            kp=float(overrides.get("kp", 0.85)),
            ki=float(overrides.get("ki", 0.12)),
            kd=float(overrides.get("kd", 0.14)),
            pulse_mode=bool(overrides.get("pulse_mode", True)),
            min_forward_pct=min_fwd,
            cruise_forward_pct=int(_clamp(int(overrides.get("cruise_forward_pct", min_fwd)), min_fwd, max_fwd)),
            reverse_supported=rev_sup,
            min_reverse_pct=min_rev,
            direction_change_delay_ms=delay_ms + 30.0,
            drag_tau_s=_clamp(float(overrides.get("drag_tau_s", 0.55)), 0.15, 2.5),
            arrive_hold_ms=_clamp(float(overrides.get("arrive_hold_ms", 350.0)), 0.0, 2000.0),
        )

        _arm_code, arm_body = self.app.boat_request("POST", "arm", {})
        session_id = arm_body["session_id"]
        watchdog_ms = int(limits.get("watchdog_ms", 500))
        keepalive_s = max(0.08, min(0.15, watchdog_ms / 3500.0))

        with self._lock:
            self._config = cfg
            self._guidance_state = GuidanceState()
            self._last_output = None
            self._last_error = None
            self._last_cmd_tuple = None
            self._last_cmd_sent_s = 0.0
            self._session_id = session_id
            self._seq = 0
            self._active = True
            self._stop_event.clear()
            thread = threading.Thread(
                target=self._run,
                args=(session_id, cfg, keepalive_s),
                name="marine-autopilot",
                daemon=True,
            )
            self._thread = thread
            thread.start()
        return self.snapshot()

    def stop(self, *, send_boat_stop: bool = True) -> dict[str, Any]:
        with self._lock:
            self._active = False
            self._stop_event.set()
            thread = self._thread
            self._thread = None
            had_session = self._session_id is not None
            self._session_id = None
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        if send_boat_stop and had_session and self.app.boat is not None:
            try:
                self.app.boat_request("POST", "stop", {})
            except Exception:
                pass
        return self.snapshot()

    def _run(self, session_id: str, cfg: AutopilotConfig, keepalive_s: float) -> None:
        try:
            while not self._stop_event.is_set():
                now_s = time.monotonic()
                now_ms = time.monotonic_ns() / 1_000_000.0
                tel = self.app.telemetry.snapshot()
                pose = tel.get("pose")
                vel_xy = tel.get("velocity_xy_mps")
                boat_obs: dict[str, Any] | None = None
                if isinstance(pose, dict):
                    boat_obs = {
                        **pose,
                        "vx_mps": vel_xy[0] if isinstance(vel_xy, list) and len(vel_xy) == 2 else None,
                        "vy_mps": vel_xy[1] if isinstance(vel_xy, list) and len(vel_xy) == 2 else None,
                        "pose_source": tel.get("source"),
                        "vision_age_ms": tel.get("vision_age_ms"),
                        "pos_sigma_m": tel.get("pos_sigma_m"),
                    }
                target_obs = tel.get("target")

                with self._lock:
                    if not self._active or self._session_id != session_id:
                        break
                    out = compute_marine_guidance(boat_obs, target_obs, now_ms, self._guidance_state, cfg)
                    self._guidance_state = out["next_state"]
                    self._last_output = out
                    should_disengage = bool(out["should_disengage"])
                    thr = int(out["throttle_pct"])
                    rud_deg = float(out["rudder_deg"])
                    steer = round(_clamp(rud_deg / cfg.max_rudder_deg, -1.0, 1.0), 4)
                    cmd_tuple = (thr, steer)
                    need_send = (
                        should_disengage
                        or self._last_cmd_tuple != cmd_tuple
                        or (now_s - self._last_cmd_sent_s) >= keepalive_s
                    )

                if need_send:
                    with self._lock:
                        if not self._active or self._session_id != session_id:
                            break
                        self._seq += 1
                        seq = self._seq
                    payload = {
                        "session_id": session_id,
                        "seq": seq,
                        "steering": 0.0 if should_disengage else steer,
                        "throttle_pct": 0 if should_disengage else thr,
                    }
                    try:
                        self.app.boat_request("POST", "control", payload)
                    except Exception as send_exc:
                        if getattr(send_exc, "code", None) == "direction_change_requires_neutral" and not should_disengage:
                            with self._lock:
                                self._seq += 1
                                seq_retry = self._seq
                            neutral_payload = {
                                "session_id": session_id,
                                "seq": seq_retry,
                                "steering": payload["steering"],
                                "throttle_pct": 0,
                            }
                            self.app.boat_request("POST", "control", neutral_payload)
                            with self._lock:
                                self._last_cmd_sent_s = time.monotonic()
                                self._last_cmd_tuple = (0, neutral_payload["steering"])
                            self._stop_event.wait(0.05)
                            continue
                        raise
                    with self._lock:
                        self._last_cmd_sent_s = time.monotonic()
                        self._last_cmd_tuple = (payload["throttle_pct"], payload["steering"])

                if should_disengage:
                    try:
                        self.app.boat_request("POST", "stop", {})
                    except Exception:
                        pass
                    with self._lock:
                        self._active = False
                        self._session_id = None
                    break

                self._stop_event.wait(0.05)
        except Exception as exc:
            with self._lock:
                self._active = False
                self._session_id = None
                self._last_error = str(exc)
            try:
                self.app.boat_request("POST", "stop", {})
            except Exception:
                pass


def estimate_drag_tau_from_history(rows: list[dict[str, Any]]) -> dict[str, Any]:
    """Identify boat hydrodynamic drag time constant tau (s) from coasting (throttle==0) telemetry segments."""
    segments: list[list[tuple[float, float]]] = []
    cur: list[tuple[float, float]] = []
    for row in rows:
        t_ms = row.get("t_ms")
        spd = row.get("speed_mps")
        thr = row.get("throttle_pct")
        src = row.get("source")
        valid = (
            isinstance(t_ms, (int, float))
            and isinstance(spd, (int, float))
            and math.isfinite(float(t_ms))
            and math.isfinite(float(spd))
            and float(spd) >= 0.04
            and (thr is None or int(thr) == 0)
            and src in ("camera", "fused")
        )
        if not valid:
            if len(cur) >= 4:
                segments.append(cur)
            cur = []
            continue
        t_f, s_f = float(t_ms), float(spd)
        if cur and (t_f - cur[-1][0] <= 0.0 or t_f - cur[-1][0] > 400.0):
            if len(cur) >= 4:
                segments.append(cur)
            cur = [(t_f, s_f)]
        else:
            cur.append((t_f, s_f))
    if len(cur) >= 4:
        segments.append(cur)

    xs: list[float] = []
    ys: list[float] = []
    used_segs = 0
    for seg in segments:
        t0, v0 = seg[0]
        dur_s = (seg[-1][0] - t0) / 1000.0
        if v0 < 0.08 or dur_s < 0.25:
            continue
        used_segs += 1
        for t_i, v_i in seg:
            if v_i > 1e-4:
                xs.append((t_i - t0) / 1000.0)
                ys.append(math.log(v_i / v0))

    if used_segs == 0 or len(xs) < 4:
        return {"estimated_drag_tau_s": None, "r_squared": None, "segments_used": used_segs, "sample_count": len(xs)}

    mean_x = sum(xs) / len(xs)
    mean_y = sum(ys) / len(ys)
    sxx = sum((x - mean_x) ** 2 for x in xs)
    sxy = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys))
    syy = sum((y - mean_y) ** 2 for y in ys)
    if sxx <= 1e-9:
        return {"estimated_drag_tau_s": None, "r_squared": None, "segments_used": used_segs, "sample_count": len(xs)}
    slope = sxy / sxx
    if slope >= -0.05:
        return {"estimated_drag_tau_s": None, "r_squared": None, "segments_used": used_segs, "sample_count": len(xs)}
    tau_s = _clamp(-1.0 / slope, 0.15, 2.5)
    r2 = (sxy * sxy) / (sxx * syy) if syy > 1e-12 else None
    return {
        "estimated_drag_tau_s": round(tau_s, 3),
        "r_squared": round(r2, 3) if r2 is not None else None,
        "segments_used": used_segs,
        "sample_count": len(xs),
    }
