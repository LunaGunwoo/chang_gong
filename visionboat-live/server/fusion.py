"""Fuse camera pose with a boat-aligned gyro Z on the Pi's monotonic clock.

XY uses only camera observations and a short, camera-derived velocity estimate.
Yaw uses a time-aligned gyro integral corrected by each accepted camera heading.
There is no accelerometer integration and no IMU-only initial position.
"""
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
import math
import threading


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _wrap(angle):
    return (angle + 180) % 360 - 180


def _clamp_norm(vx, vy, max_mag):
    mag = math.hypot(vx, vy)
    if mag <= max_mag or mag <= 1e-12:
        return vx, vy
    scale = max_mag / mag
    return vx * scale, vy * scale


def _point(value, *, heading=False):
    if value is None:
        return None
    keys = ('x_m', 'y_m', 'yaw_deg') if heading else ('x_m', 'y_m')
    if not isinstance(value, dict) or any(not _finite(value.get(key)) for key in keys):
        raise ValueError('camera coordinates must be finite')
    result = {key: float(value[key]) for key in keys}
    if abs(result['x_m']) > 1000 or abs(result['y_m']) > 1000:
        raise ValueError('camera coordinates exceed the API range')
    if heading:
        result['yaw_deg'] = _wrap(result['yaw_deg'])
    return result


@dataclass(frozen=True)
class _Pose:
    t_ms: float
    camera_x_m: float
    camera_y_m: float
    x_m: float
    y_m: float
    yaw_deg: float
    velocity: tuple[float, float] | None
    camera_yaw_deg: float
    camera_yaw_rate_dps: float | None
    gyro_corrected: bool
    accel: tuple[float, float] | None = None
    camera_yaw_accel_dps2: float | None = None


class PoseFusion:
    """Bounded fusion of calibrated metric poses and IMU (gyro Z + XY accel).

    Callers convert the camera capture/receive times and IMU sample times to
    Pi monotonic milliseconds before ingestion. The gyro must be mounted so Z
    is vertical to the boat; gyro_z_sign sets positive yaw to CCW in world XY.
    When imu_fallback_ms == 0 (default), camera loss clears the position immediately.
    When imu_fallback_ms > 0, missing/expired boat AprilTag poses smoothly fall
    back to IMU dead-reckoning for up to imu_fallback_ms.
    """

    max_pose_age_ms = 250
    max_target_age_ms = 1000
    max_imu_age_ms = 200
    imu_edge_ms = 120
    imu_gap_ms = 240
    prediction_label_after_ms = 100
    max_speed_mps = 1.5
    position_gain = 0.82
    heading_gain = 0.55
    fallback_max_imu_age_ms = 500
    fallback_vel_damping_hz = 1.6
    fallback_accel_deadband_mps2 = 0.15
    fallback_max_accel_mps2 = 2.5
    fallback_bound_radius_m = 0.60
    wall_clamp_radius_m = 0.58
    hard_reject_radius_m = 0.90
    max_target_speed_mps = 0.8
    max_target_accel_mps2 = 0.6

    def __init__(
        self,
        gyro_z_sign=1,
        imu_fallback_ms=0,
        target_hold_ms=0,
        kinematic_hold_ms=0,
        drag_tau_s=0.55,
        yaw_drag_tau_s=0.35,
        static_target=False,
        auto_gyro_bias=False,
    ):
        if not _finite(gyro_z_sign) or gyro_z_sign not in (-1, 1):
            raise ValueError('gyro_z_sign must be +1 or -1')
        if not _finite(imu_fallback_ms) or imu_fallback_ms < 0:
            raise ValueError('imu_fallback_ms must be non-negative')
        if not _finite(target_hold_ms) or target_hold_ms < 0:
            raise ValueError('target_hold_ms must be non-negative')
        if not _finite(kinematic_hold_ms) or kinematic_hold_ms < 0:
            raise ValueError('kinematic_hold_ms must be non-negative')
        if not _finite(drag_tau_s) or drag_tau_s <= 0:
            raise ValueError('drag_tau_s must be positive')
        if not _finite(yaw_drag_tau_s) or yaw_drag_tau_s <= 0:
            raise ValueError('yaw_drag_tau_s must be positive')
        self._gyro_z_sign = gyro_z_sign
        self._imu_fallback_ms = float(imu_fallback_ms)
        self._target_hold_ms = float(target_hold_ms)
        self._kinematic_hold_ms = float(kinematic_hold_ms)
        self._drag_tau_s = float(drag_tau_s)
        self._yaw_drag_tau_s = float(yaw_drag_tau_s)
        self._static_target = bool(static_target)
        self._auto_gyro_bias = bool(auto_gyro_bias)
        self._lock = threading.RLock()
        self.reset()

    def reset(self):
        with self._lock:
            self._imu = deque(maxlen=128)
            self._imu_accel = deque(maxlen=128)
            self._last_capture_ms = None
            self._last_receive_ms = None
            self._raw_pose = None
            self._target = None
            self._target_state = None
            self._target_outlier = None
            self._pose = None
            self._fallback = None
            self._pos_error = None
            self._yaw_error = None
            self._last_control = None
            self._online_gyro_bias = 0.0

    def observe_control(self, throttle_pct, steering, sample_ms):
        if not _finite(sample_ms) or sample_ms < 0 or not _finite(throttle_pct) or not _finite(steering):
            return False
        with self._lock:
            self._last_control = (float(sample_ms), int(throttle_pct), float(steering))
        return True

    def observe_imu(self, gyro_z_dps, sample_ms, accel_xy_mps2=None):
        if not _finite(sample_ms) or sample_ms < 0 or not _finite(gyro_z_dps) or abs(gyro_z_dps) > 720:
            return False
        accel = None
        if accel_xy_mps2 is not None:
            if (not isinstance(accel_xy_mps2, (tuple, list)) or len(accel_xy_mps2) != 2
                    or not all(_finite(v) for v in accel_xy_mps2)):
                return False
            accel = (float(accel_xy_mps2[0]), float(accel_xy_mps2[1]))
        with self._lock:
            if self._imu and sample_ms <= self._imu[-1][0]:
                return False
            raw_gz = float(gyro_z_dps)
            if self._auto_gyro_bias and abs(raw_gz) < 3.0:
                ctrl_idle = self._last_control is None or self._last_control[1] == 0
                pose_still = (
                    self._pose is not None
                    and self._pose.velocity is not None
                    and math.hypot(*self._pose.velocity) < 0.02
                )
                if ctrl_idle and pose_still:
                    self._online_gyro_bias += 0.02 * (raw_gz - self._online_gyro_bias)
            signed_rate = self._gyro_z_sign * (raw_gz - self._online_gyro_bias)
            self._imu.append((sample_ms, signed_rate))
            self._imu_accel.append((sample_ms, accel))
            if self._imu_fallback_ms > 0 and self._fallback is not None:
                self._advance_fallback_sample(sample_ms, signed_rate, accel)
        return True

    def _step_fallback(self, state, dt_ms, rate_dps, accel_xy):
        t_ms, x_m, y_m, yaw_deg, vx, vy, anchor_t_ms, _prev_rate, fb_ax, fb_ay, fb_yaw_accel = state
        if dt_ms <= 0 or dt_ms > self.fallback_max_imu_age_ms:
            return (t_ms + dt_ms, x_m, y_m, yaw_deg, vx, vy, anchor_t_ms, rate_dps, fb_ax, fb_ay, fb_yaw_accel)
        dt = dt_ms / 1000.0
        yaw_mid_deg = _wrap(yaw_deg + 0.5 * (_prev_rate + rate_dps) * dt * 0.5)
        next_yaw = _wrap(yaw_deg + 0.5 * (_prev_rate + rate_dps) * dt)
        ax_w, ay_w = fb_ax, fb_ay
        if accel_xy is not None:
            ax_b, ay_b = accel_xy
            if abs(ax_b) < self.fallback_accel_deadband_mps2:
                ax_b = 0.0
            if abs(ay_b) < self.fallback_accel_deadband_mps2:
                ay_b = 0.0
            ax_b = max(-self.fallback_max_accel_mps2, min(self.fallback_max_accel_mps2, ax_b))
            ay_b = max(-self.fallback_max_accel_mps2, min(self.fallback_max_accel_mps2, ay_b))
            rad = math.radians(yaw_mid_deg)
            cos_y, sin_y = math.cos(rad), math.sin(rad)
            ax_w = ax_b * cos_y - ay_b * sin_y
            ay_w = ax_b * sin_y + ay_b * cos_y
        decay = math.exp(-self.fallback_vel_damping_hz * dt)
        vx_next = vx * decay + ax_w * dt
        vy_next = vy * decay + ay_w * dt
        speed = math.hypot(vx_next, vy_next)
        if speed > self.max_speed_mps:
            scale = self.max_speed_mps / speed
            vx_next *= scale
            vy_next *= scale
        x_next = x_m + 0.5 * (vx + vx_next) * dt
        y_next = y_m + 0.5 * (vy + vy_next) * dt
        r = math.hypot(x_next, y_next)
        if r > self.fallback_bound_radius_m:
            s = self.fallback_bound_radius_m / r
            x_next *= s
            y_next *= s
        return (t_ms + dt_ms, x_next, y_next, next_yaw, vx_next, vy_next, anchor_t_ms, rate_dps, fb_ax, fb_ay, fb_yaw_accel)

    def _advance_fallback_sample(self, sample_ms, rate_dps, accel_xy):
        fb = self._fallback
        if fb is None or sample_ms <= fb[0]:
            return
        if sample_ms - fb[6] > self._imu_fallback_ms:
            return
        self._fallback = self._step_fallback(fb, sample_ms - fb[0], rate_dps, accel_xy)

    def _gyro_rate_at(self, t_ms, samples, times):
        index = bisect_left(times, t_ms)
        if index < len(times) and times[index] == t_ms:
            return samples[index][1]
        if index == 0:
            return samples[0][1] if times[0] - t_ms <= self.imu_edge_ms else None
        if index == len(times):
            return samples[-1][1] if t_ms - times[-1] <= self.imu_edge_ms else None
        left_t, left_rate = samples[index - 1]
        right_t, right_rate = samples[index]
        if right_t - left_t > self.imu_gap_ms:
            return None
        fraction = (t_ms - left_t) / (right_t - left_t)
        return left_rate + fraction * (right_rate - left_rate)

    def _gyro_integral(self, start_ms, end_ms, samples=None):
        samples = tuple(self._imu) if samples is None else samples
        if not samples or not 0 <= end_ms - start_ms <= self.max_pose_age_ms:
            return None
        times = tuple(t for t, _rate in samples)
        start_rate = self._gyro_rate_at(start_ms, samples, times)
        end_rate = self._gyro_rate_at(end_ms, samples, times)
        if start_rate is None or end_rate is None:
            return None
        inside = ((t, rate) for t, rate in samples if start_ms < t < end_ms)
        points = [(start_ms, start_rate), *inside, (end_ms, end_rate)]
        if any(right[0] - left[0] > self.imu_gap_ms for left, right in zip(points, points[1:])):
            return None
        return sum((right[0] - left[0]) * (left[1] + right[1]) / 2000
                   for left, right in zip(points, points[1:]))

    def _sanitize_pool_point(self, pt):
        if pt is None:
            return None, False
        r = math.hypot(pt['x_m'], pt['y_m'])
        if r > self.hard_reject_radius_m:
            return None, True
        if r > self.fallback_bound_radius_m and r > 1e-12:
            s = self.wall_clamp_radius_m / r
            clamped = dict(pt)
            clamped['x_m'] = pt['x_m'] * s
            clamped['y_m'] = pt['y_m'] * s
            return clamped, False
        return pt, False

    def observe_vision(self, boat, target, capture_ms, received_ms):
        if (not _finite(capture_ms) or not _finite(received_ms)
                or not 0 <= capture_ms <= received_ms):
            return False
        try:
            boat = _point(boat, heading=True)
            target = _point(target)
        except ValueError:
            return False
        with self._lock:
            if self._last_capture_ms is not None and (
                capture_ms <= self._last_capture_ms or received_ms < self._last_receive_ms
            ):
                return False
            boat, boat_rejected = self._sanitize_pool_point(boat)
            target, target_rejected = self._sanitize_pool_point(target)
            self._last_capture_ms = capture_ms
            self._last_receive_ms = received_ms
            if not boat_rejected:
                self._raw_pose = boat
            if not target_rejected:
                self._target = target
                if target is not None and self._target_hold_ms > 0:
                    self._update_target_state(target, capture_ms)
            if boat_rejected:
                return True
            if boat is None or received_ms - capture_ms >= self.max_pose_age_ms:
                self._pose = None
                self._pos_error = self._yaw_error = None
                return True
            self._update_pose(boat, capture_ms, received_ms)
        return True

    def _update_target_state(self, target, capture_ms):
        tx, ty = target['x_m'], target['y_m']
        prev = self._target_state
        if self._static_target:
            if prev is None:
                self._target_state = (capture_ms, tx, ty, 0.0, 0.0, 0.0, 0.0, 1)
                self._target_outlier = None
                return
            _t0, x0, y0, _vx0, _vy0, _ax0, _ay0, count = prev
            jump = math.hypot(tx - x0, ty - y0)
            if jump > 0.12 and count >= 2:
                if self._target_outlier is not None and math.hypot(tx - self._target_outlier[1], ty - self._target_outlier[2]) <= 0.06:
                    streak = self._target_outlier[0] + 1
                else:
                    streak = 1
                if streak < 3:
                    self._target_outlier = (streak, tx, ty)
                    return
            self._target_outlier = None
            disp_x = 0.25 * tx + 0.75 * x0
            disp_y = 0.25 * ty + 0.75 * y0
            self._target_state = (capture_ms, disp_x, disp_y, 0.0, 0.0, 0.0, 0.0, count + 1)
            self._target = {'x_m': disp_x, 'y_m': disp_y}
            return

        if prev is None or capture_ms - prev[0] > 8000:
            self._target_state = (capture_ms, tx, ty, 0.0, 0.0, 0.0, 0.0, 1)
            return
        t0, x0, y0, vx0, vy0, ax0, ay0, count = prev
        dt_s = (capture_ms - t0) / 1000.0
        vx, vy, ax, ay = vx0, vy0, ax0, ay0
        if 0.025 <= dt_s <= 8.0:
            vx_meas = (tx - x0) / dt_s
            vy_meas = (ty - y0) / dt_s
            if math.hypot(vx_meas, vy_meas) <= self.max_target_speed_mps:
                alpha_v = 1.0 if count == 1 else 0.55
                vx = alpha_v * vx_meas + (1.0 - alpha_v) * vx0
                vy = alpha_v * vy_meas + (1.0 - alpha_v) * vy0
                if math.hypot(vx, vy) < 0.015:
                    vx = vy = 0.0
                if count >= 2 and dt_s <= 1.5:
                    ax_meas, ay_meas = _clamp_norm((vx - vx0) / dt_s, (vy - vy0) / dt_s, self.max_target_accel_mps2)
                    alpha_a = 1.0 if count == 2 else 0.40
                    ax, ay = _clamp_norm(
                        alpha_a * ax_meas + (1.0 - alpha_a) * ax0,
                        alpha_a * ay_meas + (1.0 - alpha_a) * ay0,
                        self.max_target_accel_mps2,
                    )
                    if math.hypot(ax, ay) < 0.02:
                        ax = ay = 0.0
        self._target_state = (capture_ms, tx, ty, vx, vy, ax, ay, count + 1)

    def _update_pose(self, boat, capture_ms, received_ms):
        raw_x, raw_y, raw_yaw = boat['x_m'], boat['y_m'], boat['yaw_deg']
        previous = self._pose
        if previous is None or capture_ms - previous.t_ms >= self.max_pose_age_ms:
            self._pose = _Pose(capture_ms, raw_x, raw_y, raw_x, raw_y, raw_yaw,
                               None, raw_yaw, None, False, None, None)
            self._fallback = (capture_ms, raw_x, raw_y, raw_yaw, 0.0, 0.0, capture_ms, 0.0, 0.0, 0.0, 0.0)
            self._pos_error = self._yaw_error = None
            return

        elapsed_s = (capture_ms - previous.t_ms) / 1000
        vx, vy = previous.velocity or (0, 0)
        x_pred = previous.x_m + vx * elapsed_s
        y_pred = previous.y_m + vy * elapsed_s
        dx, dy = raw_x - x_pred, raw_y - y_pred
        self._pos_error = math.hypot(dx, dy)
        rotation = self._gyro_integral(previous.t_ms, capture_ms,
                                       [(t, rate) for t, rate in self._imu if t <= received_ms])
        yaw_pred = None if rotation is None else _wrap(previous.yaw_deg + rotation)
        self._yaw_error = None if yaw_pred is None else _wrap(raw_yaw - yaw_pred)
        # One implausible measurement cannot jump the estimate. If the camera
        # keeps disagreeing, the old estimate expires and the next fix anchors.
        if (self._pos_error > max(0.20, self.max_speed_mps * elapsed_s)
                or (self._yaw_error is not None and abs(self._yaw_error) > 55)):
            return

        velocity = previous.velocity
        accel = previous.accel
        yaw_rate = previous.camera_yaw_rate_dps
        yaw_accel = previous.camera_yaw_accel_dps2
        if elapsed_s >= 0.04:
            measured = ((raw_x - previous.camera_x_m) / elapsed_s,
                        (raw_y - previous.camera_y_m) / elapsed_s)
            if math.hypot(*measured) <= self.max_speed_mps:
                velocity = measured if velocity is None else tuple(
                    0.65 * new + 0.35 * old for old, new in zip(velocity, measured))
                if previous.velocity is not None and velocity is not None:
                    ax_m, ay_m = _clamp_norm(
                        (velocity[0] - previous.velocity[0]) / elapsed_s,
                        (velocity[1] - previous.velocity[1]) / elapsed_s,
                        1.5,
                    )
                    if accel is None:
                        accel = (ax_m, ay_m)
                    else:
                        accel = _clamp_norm(
                            0.40 * ax_m + 0.60 * accel[0],
                            0.40 * ay_m + 0.60 * accel[1],
                            1.5,
                        )
                    if math.hypot(*accel) < 0.02:
                        accel = (0.0, 0.0)
            else:
                velocity = None
                accel = None
            yaw_rate = _wrap(raw_yaw - previous.camera_yaw_deg) / elapsed_s
            if abs(yaw_rate) > 720:
                yaw_rate = None
                yaw_accel = None
            elif previous.camera_yaw_rate_dps is not None:
                ya_m = max(-360.0, min(360.0, (yaw_rate - previous.camera_yaw_rate_dps) / elapsed_s))
                yaw_accel = ya_m if yaw_accel is None else max(-360.0, min(360.0, 0.40 * ya_m + 0.60 * yaw_accel))
                if abs(yaw_accel) < 2.0:
                    yaw_accel = 0.0
        yaw = raw_yaw if yaw_pred is None else _wrap(yaw_pred + self.heading_gain * self._yaw_error)
        nx_pos = x_pred + self.position_gain * dx
        ny_pos = y_pred + self.position_gain * dy
        r_pos = math.hypot(nx_pos, ny_pos)
        if r_pos > self.fallback_bound_radius_m and r_pos > 1e-12:
            ux, uy = nx_pos / r_pos, ny_pos / r_pos
            nx_pos = ux * self.wall_clamp_radius_m
            ny_pos = uy * self.wall_clamp_radius_m
            if velocity is not None:
                v_rad = velocity[0] * ux + velocity[1] * uy
                if v_rad > 0.0:
                    velocity = (velocity[0] - v_rad * ux, velocity[1] - v_rad * uy)
        self._pose = _Pose(capture_ms, raw_x, raw_y, nx_pos,
                           ny_pos, yaw, velocity, raw_yaw,
                           yaw_rate, yaw_pred is not None, accel, yaw_accel)
        vx_f, vy_f = self._pose.velocity or (0.0, 0.0)
        ax_f, ay_f = self._pose.accel or (0.0, 0.0)
        rate_f = self._pose.camera_yaw_rate_dps or 0.0
        ya_f = self._pose.camera_yaw_accel_dps2 or 0.0
        self._fallback = (capture_ms, self._pose.x_m, self._pose.y_m, self._pose.yaw_deg,
                          vx_f, vy_f, capture_ms, rate_f, ax_f, ay_f, ya_f)

    def snapshot(self, now_ms):
        """Read pose and ages without advancing filters or creating a sample."""
        with self._lock:
            return self._snapshot(now_ms)

    def _snapshot(self, now_ms):
        fix = self._pose
        last_frame = self._last_capture_ms
        frame_age = None if last_frame is None or last_frame > now_ms else now_ms - last_frame
        vision_age = frame_age if fix is None or fix.t_ms > now_ms else now_ms - fix.t_ms
        valid_target = frame_age is not None and frame_age < self.max_target_age_ms
        valid_raw = frame_age is not None and frame_age < self.max_pose_age_ms
        imu_samples = [(t, rate) for t, rate in self._imu if t <= now_ms]
        imu_age = None if not imu_samples else now_ms - imu_samples[-1][0]
        skew = None if last_frame is None or not imu_samples else min(
            abs(last_frame - t) for t, _rate in imu_samples)
        source = 'waiting' if last_frame is None else 'stale'
        pose = None
        vel_xy = None
        pos_sigma_m = None
        if fix is not None and vision_age is not None and vision_age < self.max_pose_age_ms:
            x, y, yaw = fix.x_m, fix.y_m, fix.yaw_deg
            rate = fix.camera_yaw_rate_dps
            vel_xy = [fix.velocity[0], fix.velocity[1]] if fix.velocity is not None else None
            pos_sigma_m = 0.015
            source = 'fused' if fix.gyro_corrected else 'camera'
            if imu_age is not None and imu_age <= self.max_imu_age_ms:
                rotation = self._gyro_integral(fix.t_ms, now_ms, imu_samples)
                if rotation is not None:
                    rate = imu_samples[-1][1]
                    yaw = _wrap(yaw + rotation)
                    if fix.velocity is not None:
                        x += fix.velocity[0] * vision_age / 1000
                        y += fix.velocity[1] * vision_age / 1000
                    if vision_age > self.prediction_label_after_ms:
                        source = 'predicted'
                        spd = math.hypot(*fix.velocity) if fix.velocity is not None else 0.0
                        pos_sigma_m = min(0.60, math.hypot(0.015, (0.10 + 0.35 * spd) * (vision_age / 1000.0)))
                    else:
                        source = 'fused'
            pose = {'x_m': x, 'y_m': y, 'yaw_deg': yaw,
                    'speed_mps': None if fix.velocity is None else math.hypot(*fix.velocity),
                    'yaw_rate_dps': rate}
        elif self._fallback is not None:
            fb = self._fallback
            if (self._imu_fallback_ms > 0 and imu_age is not None
                    and imu_age <= self.fallback_max_imu_age_ms):
                if 0 <= now_ms - fb[6] <= self._imu_fallback_ms:
                    dt_tail = now_ms - fb[0]
                    if 0 <= dt_tail <= self.fallback_max_imu_age_ms:
                        fb = self._step_fallback(fb, dt_tail, fb[7], None)
                    source = 'imu_fallback'
                    vel_xy = [fb[4], fb[5]]
                    age_s = max(0.0, (now_ms - fb[6]) / 1000.0)
                    spd_fb = math.hypot(fb[4], fb[5])
                    pos_sigma_m = min(0.60, math.hypot(0.02, (0.12 + 0.40 * spd_fb) * age_s))
                    pose = {
                        'x_m': fb[1],
                        'y_m': fb[2],
                        'yaw_deg': fb[3],
                        'speed_mps': spd_fb,
                        'yaw_rate_dps': fb[7],
                    }
            elif self._kinematic_hold_ms > 0 and 0 <= now_ms - fb[6] <= self._kinematic_hold_ms:
                dt_s = max(0.0, (now_ms - fb[0]) / 1000.0)
                vx_f, vy_f, prev_rate = fb[4], fb[5], fb[7]
                tau_v = self._drag_tau_s
                decay_v = math.exp(-dt_s / tau_v)
                coast_v = tau_v * (1.0 - decay_v)
                vx_k = vx_f * decay_v
                vy_k = vy_f * decay_v
                x_k = fb[1] + vx_f * coast_v
                y_k = fb[2] + vy_f * coast_v
                if self._last_control is not None and 0 <= now_ms - self._last_control[0] <= 600:
                    ctrl_thr = self._last_control[1]
                    if abs(ctrl_thr) >= 70:
                        thrust_a = 0.25 * (1.0 if ctrl_thr > 0 else -1.0)
                        rad0 = math.radians(fb[3])
                        ax_u = thrust_a * math.cos(rad0)
                        ay_u = thrust_a * math.sin(rad0)
                        eff_dt = min(dt_s, 0.5)
                        vx_k += ax_u * eff_dt
                        vy_k += ay_u * eff_dt
                        x_k += 0.5 * ax_u * eff_dt * eff_dt
                        y_k += 0.5 * ay_u * eff_dt * eff_dt
                vx_k, vy_k = _clamp_norm(vx_k, vy_k, self.max_speed_mps)
                r_k = math.hypot(x_k, y_k)
                if r_k > self.fallback_bound_radius_m and r_k > 1e-12:
                    s_k = self.fallback_bound_radius_m / r_k
                    x_k *= s_k
                    y_k *= s_k
                    nx, ny = x_k / self.fallback_bound_radius_m, y_k / self.fallback_bound_radius_m
                    v_rad = vx_k * nx + vy_k * ny
                    if v_rad > 0:
                        vx_k -= v_rad * nx
                        vy_k -= v_rad * ny
                if math.hypot(vx_k, vy_k) < 0.008:
                    vx_k = vy_k = 0.0
                tau_w = self._yaw_drag_tau_s
                decay_w = math.exp(-dt_s / tau_w)
                coast_w = tau_w * (1.0 - decay_w)
                yaw_k = _wrap(fb[3] + prev_rate * coast_w)
                rate_k = max(-360.0, min(360.0, prev_rate * decay_w))
                source = 'imu_fallback'
                vel_xy = [vx_k, vy_k]
                spd_k = math.hypot(vx_k, vy_k)
                pos_sigma_m = min(0.60, math.hypot(0.02, (0.12 + 0.40 * spd_k) * dt_s))
                pose = {
                    'x_m': x_k,
                    'y_m': y_k,
                    'yaw_deg': yaw_k,
                    'speed_mps': spd_k,
                    'yaw_rate_dps': rate_k,
                }
        target_out = self._target.copy() if valid_target and self._target is not None else None
        if target_out is None and self._target_hold_ms > 0 and self._target_state is not None:
            t0, x0, y0, vx0, vy0, _ax0, _ay0, _cnt = self._target_state
            if 0 <= now_ms - t0 <= self._target_hold_ms:
                if self._static_target:
                    xp, yp = x0, y0
                else:
                    dt_s = max(0.0, (now_ms - t0) / 1000.0)
                    tau_t = 0.45
                    coast_t = tau_t * (1.0 - math.exp(-dt_s / tau_t))
                    xp = x0 + vx0 * coast_t
                    yp = y0 + vy0 * coast_t
                    rp = math.hypot(xp, yp)
                    if rp > self.fallback_bound_radius_m and rp > 1e-12:
                        sp = self.fallback_bound_radius_m / rp
                        xp *= sp
                        yp *= sp
                target_out = {'x_m': xp, 'y_m': yp}
        return {'source': source, 'pose': pose,
                'velocity_xy_mps': [round(vel_xy[0], 4), round(vel_xy[1], 4)] if vel_xy is not None else None,
                'pos_sigma_m': round(pos_sigma_m, 4) if pos_sigma_m is not None else None,
                'raw_pose': self._raw_pose.copy() if valid_raw and self._raw_pose is not None else None,
                'target': target_out,
                'vision_age_ms': vision_age, 'imu_age_ms': imu_age, 'skew_ms': skew,
                'position_residual_m': self._pos_error if valid_raw else None,
                'yaw_residual_deg': self._yaw_error if valid_raw else None}
