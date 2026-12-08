"""Recorded drive telemetry. All event times are in the Pi's monotonic domain."""

import csv
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
from io import StringIO
import logging
import math
from pathlib import Path
import queue
import threading
import time
from uuid import uuid4

if __package__:
    from .fusion import PoseFusion
else:
    from fusion import PoseFusion


# Future state and action must both be associated with a fresh camera frame.
PAIR_MAX_AGE_MS = 250
PAIR_MAX_STEP_MS = 500
MAX_SENSOR_SKEW_MS = 200
DEFAULT_RETAIN = 6000
HISTORY_ROWS = 120
POSE_COLUMNS = ('x_m', 'y_m', 'yaw_deg', 'speed_mps', 'yaw_rate_dps')
FRAME_COLUMNS = (
    't_ms', *POSE_COLUMNS, 'raw_x_m', 'raw_y_m', 'raw_yaw_deg',
    'fused_x_m', 'fused_y_m', 'fused_yaw_deg',
    'target_x_m', 'target_y_m', 'vision_age_ms', 'imu_age_ms', 'skew_ms',
    'position_residual_m', 'yaw_residual_deg', 'throttle_pct', 'steering', 'source',
)
IMU_COLUMNS = (
    'imu_t_ms', 'mag_t_ms',
    *('accel_' + axis + '_mps2' for axis in 'xyz'),
    *('gyro_' + axis + '_dps' for axis in 'xyz'),
    *('mag_' + axis + '_ut' for axis in 'xyz'),
)
STATE_COLUMNS = ('run_id', 'mode', 'episode', 'state', 'stop_reason', *FRAME_COLUMNS, *IMU_COLUMNS)
TRANSITION_COLUMNS = (
    'run_id', 'mode', 'episode', 'seq', 'action_sent_ms', 'action_ack_ms', 'dt_ms',
    'steering', 'throttle_pct',
    *('state_' + key for key in ('t_ms', *POSE_COLUMNS, 'target_x_m', 'target_y_m')),
    *('next_' + key for key in ('t_ms', *POSE_COLUMNS, 'target_x_m', 'target_y_m')),
)


def monotonic_ms():
    return time.monotonic_ns() / 1_000_000


def _setting(env, key, default, minimum, maximum):
    value = float(env.get(key, default))
    if not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(f'{key} must be within {minimum} and {maximum}')
    return value


@dataclass(frozen=True)
class CsvAttachment:
    filename: str
    data: bytes


class CsvArchive:
    """Optional disk writer. Never wait for disk I/O in a control request."""

    def __init__(self, directory, run_id):
        self.queue = queue.Queue(maxsize=4096)
        self.stop = threading.Event()
        self.failed = threading.Event()
        self.dropped = 0
        self.files = {}
        self.writers = {}
        self.thread = None
        if not directory:
            return

        path = Path(directory).expanduser()
        path.mkdir(parents=True, exist_ok=True, mode=0o700)
        slug = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + run_id
        try:
            for stream, fields in (('telemetry', STATE_COLUMNS), ('transitions', TRANSITION_COLUMNS)):
                handle = (path / f'{slug}-{stream}.csv').open('x', encoding='utf-8', newline='')
                self.files[stream] = handle
                writer = csv.DictWriter(handle, fields, extrasaction='ignore')
                writer.writeheader()
                handle.flush()
                self.writers[stream] = writer
        except OSError:
            for handle in self.files.values():
                handle.close()
            raise

        self.thread = threading.Thread(target=self._write, name='visionboat-csv', daemon=True)
        self.thread.start()

    def _write(self):
        try:
            while not self.stop.is_set() or not self.queue.empty():
                try:
                    stream, row = self.queue.get(timeout=.1)
                except queue.Empty:
                    continue
                self.writers[stream].writerow(row)
                self.files[stream].flush()
        except (OSError, ValueError) as error:
            self.failed.set()
            logging.warning('Telemetry CSV recording failed: %s', type(error).__name__)
        finally:
            for handle in self.files.values():
                try:
                    handle.close()
                except OSError:
                    self.failed.set()

    def append(self, stream, row):
        if not self.thread or self.stop.is_set() or self.failed.is_set():
            return
        try:
            self.queue.put_nowait((stream, row))
        except queue.Full:
            self.dropped += 1

    def close(self):
        if self.thread:
            self.stop.set()
            self.thread.join(timeout=2)


class DriveTelemetry:
    def __init__(self, mode, env, *, clock=monotonic_ms, capacity=DEFAULT_RETAIN):
        self.mode, self.clock = mode, clock
        self.camera_lag_ms = _setting(env, 'VISIONBOAT_CAMERA_LAG_MS', 0, 0, 2000)
        self.imu_lag_ms = _setting(env, 'VISIONBOAT_IMU_LAG_MS', 0, 0, 2000)
        self.gyro_bias = _setting(env, 'VISIONBOAT_GYRO_Z_BIAS_DPS', 0, -200, 200)
        gyro_z_sign = _setting(env, 'VISIONBOAT_GYRO_Z_SIGN', 1, -1, 1)
        if gyro_z_sign not in (-1, 1):
            raise ValueError('VISIONBOAT_GYRO_Z_SIGN must be -1 or 1')
        imu_fallback_ms = _setting(env, 'VISIONBOAT_IMU_FALLBACK_MS', 60000, 0, 300000)
        target_hold_ms = _setting(env, 'VISIONBOAT_TARGET_HOLD_MS', 60000, 0, 300000)
        kinematic_hold_ms = _setting(env, 'VISIONBOAT_KINEMATIC_HOLD_MS', 0, 0, 300000)
        static_target = str(env.get('VISIONBOAT_STATIC_TARGET', '0')).lower() in ('1', 'true', 'yes')
        auto_gyro_bias = str(env.get('VISIONBOAT_AUTO_GYRO_BIAS', '0')).lower() in ('1', 'true', 'yes')

        self.fusion = PoseFusion(
            gyro_z_sign=int(gyro_z_sign),
            imu_fallback_ms=imu_fallback_ms,
            target_hold_ms=target_hold_ms,
            kinematic_hold_ms=kinematic_hold_ms,
            static_target=static_target,
            auto_gyro_bias=auto_gyro_bias,
        )
        self.run_id = uuid4().hex[:12]
        self.archive = CsvArchive(env.get('VISIONBOAT_LOG_DIR'), self.run_id)
        self.lock = threading.Lock()
        self.states = deque(maxlen=capacity)
        self.transitions = deque(maxlen=capacity)
        self.episode = 0
        self.session = None
        self.started_ms = None
        self.last_seq = None
        self.last_frame = None
        self.pending = None
        self.vision_ms = None
        self.imu = None
        self.mag = None
        self.outputs = deque(maxlen=64)

    def _output_event(self, stamp, output, state, reason=None):
        self.outputs.append((stamp, output, state, reason))

    def _append(self, stream, row):
        (self.states if stream == 'telemetry' else self.transitions).append(row)
        self.archive.append(stream, row)

    def on_arm(self, session, received_ms):
        with self.lock:
            self.episode += 1
            self.session, self.started_ms = session, received_ms
            self.last_seq, self.pending = None, None
            self.fusion.observe_control(0, 0.0, received_ms)
            self._output_event(received_ms, {'throttle_pct': 0, 'steering': 0}, 'armed')

    def _disarm(self):
        self.session, self.started_ms = None, None
        self.last_seq, self.pending = None, None

    def on_stop(self, received_ms):
        with self.lock:
            reason = 'requested' if self.session else (self.outputs[-1][3] if self.outputs else None)
            self._disarm()
            self.fusion.observe_control(0, 0.0, received_ms)
            self._output_event(received_ms, {'throttle_pct': 0, 'steering': 0}, 'stopped', reason)

    def on_link_loss(self):
        with self.lock:
            self._disarm()
            self.fusion.observe_control(0, 0.0, self.clock())
            self._output_event(self.clock(), None, None)
            self.imu = self.mag = None

    def on_status(self, status, sent_ms, received_ms):
        imu = status['imu']
        midpoint_ms = (sent_ms + received_ms) / 2
        with self.lock:
            if status['state'] != 'armed':
                self._disarm()
            elif status['last_seq'] != self.last_seq:
                self.pending = None
            out = status.get('output')
            if isinstance(out, dict) and 'throttle_pct' in out and 'steering' in out:
                self.fusion.observe_control(out['throttle_pct'], out['steering'], received_ms)
            self._output_event(received_ms, out, status['state'], status['stop_reason'])
            if imu is None:
                self.imu = self.mag = None
                return

            sample_ms = midpoint_ms - imu['sample_age_ms'] - self.imu_lag_ms
            if received_ms - sample_ms <= MAX_SENSOR_SKEW_MS and (self.imu is None or sample_ms > self.imu[0]):
                self.imu = (sample_ms, imu['accel_mps2'], imu['gyro_dps'])
                self.fusion.observe_imu(
                    imu['gyro_dps']['z'] - self.gyro_bias,
                    sample_ms,
                    accel_xy_mps2=(imu['accel_mps2']['x'], imu['accel_mps2']['y']),
                )
            if 'mag_ut' in imu:
                mag_ms = midpoint_ms - imu['mag_sample_age_ms'] - self.imu_lag_ms
                if received_ms - mag_ms <= MAX_SENSOR_SKEW_MS and (self.mag is None or mag_ms > self.mag[0]):
                    self.mag = (mag_ms, imu['mag_ut'])

    def command_started(self, payload, sent_ms):
        """Snapshot a measured frame before forwarding the next command."""
        with self.lock:
            if not self.session or not isinstance(payload, dict) or payload.get('session_id') != self.session:
                return None
            # Sending another command censors a still-unmatched transition.
            self.pending = None
            before = self.last_frame
            if (before and self.started_ms <= before['t_ms'] <= sent_ms
                    and sent_ms - before['t_ms'] <= PAIR_MAX_AGE_MS):
                return before, sent_ms
            return None

    def on_control(self, payload, reply, received_ms, candidate):
        with self.lock:
            if payload['session_id'] != self.session:
                return
            self.last_seq = reply['seq']
            out = reply['output']
            self.fusion.observe_control(out['throttle_pct'], out['steering'], received_ms)
            self._output_event(received_ms, out, 'armed')
            if candidate is not None:
                before, sent_ms = candidate
                self.pending = (before, sent_ms, received_ms, reply)

    def _imu_fields(self, capture_ms, received_ms):
        data = {}
        if self.imu:
            stamp, accel, gyro = self.imu
            if abs(capture_ms - stamp) <= MAX_SENSOR_SKEW_MS and received_ms - stamp <= 2 * MAX_SENSOR_SKEW_MS:
                data['imu_t_ms'] = stamp
                for axis in 'xyz':
                    data[f'accel_{axis}_mps2'] = accel[axis]
                    data[f'gyro_{axis}_dps'] = gyro[axis]
        if self.mag:
            stamp, axes = self.mag
            if abs(capture_ms - stamp) <= MAX_SENSOR_SKEW_MS and received_ms - stamp <= 2 * MAX_SENSOR_SKEW_MS:
                data['mag_t_ms'] = stamp
                for axis in 'xyz':
                    data[f'mag_{axis}_ut'] = axes[axis]
        return data

    def on_vision(self, observation, received_ms):
        capture_ms = received_ms - observation['capture_age_ms'] - self.camera_lag_ms
        boat, target = observation['boat'], observation['target']
        with self.lock:
            if self.vision_ms is not None and capture_ms <= self.vision_ms:
                return
            self.vision_ms = capture_ms
            if not self.fusion.observe_vision(boat, target, capture_ms, received_ms):
                return

            if boat is None or received_ms - capture_ms > PAIR_MAX_AGE_MS:
                self.last_frame = None
                self.pending = None
                return
            at_capture = self.fusion.snapshot(capture_ms)
            if at_capture['vision_age_ms'] != 0 or at_capture['pose'] is None:
                # The fusion filter rejected this camera measurement; keep it out of labels.
                self.last_frame = None
                self.pending = None
                return
            resolved = self.fusion.snapshot(received_ms)

            event = next((event for event in reversed(self.outputs) if event[0] <= capture_ms), None)
            output, state, stop_reason = event[1:] if event and capture_ms - event[0] <= 500 else (None, None, None)
            row = {
                'run_id': self.run_id, 'mode': self.mode,
                'episode': self.episode if self.session and capture_ms >= self.started_ms else None,
                'state': state, 'stop_reason': stop_reason, 't_ms': capture_ms,
                # Keep measured camera coordinates in the training labels.
                **at_capture['pose'], **boat,
                'raw_x_m': boat['x_m'], 'raw_y_m': boat['y_m'], 'raw_yaw_deg': boat['yaw_deg'],
                # Display the corrected estimate at camera time, before extrapolation.
                'fused_x_m': at_capture['pose']['x_m'],
                'fused_y_m': at_capture['pose']['y_m'],
                'fused_yaw_deg': at_capture['pose']['yaw_deg'],
                'target_x_m': target['x_m'] if target else None,
                'target_y_m': target['y_m'] if target else None,
                'source': at_capture['source'],
                **{key: resolved[key] for key in (
                    'vision_age_ms', 'imu_age_ms', 'skew_ms', 'position_residual_m', 'yaw_residual_deg'
                )},
                **(output or {}),
                **self._imu_fields(capture_ms, received_ms),
            }
            self._append('telemetry', row)
            self.last_frame = row
            self._finish_transition(row)

    def _finish_transition(self, after):
        if self.pending is None:
            return
        before, sent_ms, ack_ms, reply = self.pending
        elapsed = after['t_ms'] - before['t_ms']
        if elapsed > PAIR_MAX_STEP_MS:
            self.pending = None
            return
        if not self.session or after['t_ms'] < ack_ms:
            return
        self.pending = None
        if before['episode'] != after['episode'] or self.last_seq != reply['seq']:
            return
        fields = ('t_ms', *POSE_COLUMNS, 'target_x_m', 'target_y_m')
        row = {
            'run_id': self.run_id, 'mode': self.mode, 'episode': self.episode,
            'seq': reply['seq'], 'action_sent_ms': sent_ms, 'action_ack_ms': ack_ms, 'dt_ms': elapsed,
            **reply['output'],
            **{'state_' + key: before[key] for key in fields},
            **{'next_' + key: after[key] for key in fields},
        }
        self._append('transitions', row)

    def snapshot(self):
        with self.lock:
            data = self.fusion.snapshot(self.clock())
            history = [{key: row.get(key) for key in FRAME_COLUMNS} for row in list(self.states)[-HISTORY_ROWS:]]
            return {
                **data, 'mode': self.mode, 'history': history,
                'recording': {
                    'state_rows': len(self.states), 'transition_rows': len(self.transitions),
                    'capacity_rows': self.states.maxlen, 'disk_enabled': self.archive.thread is not None,
                    'disk_error': self.archive.failed.is_set(), 'disk_dropped': self.archive.dropped,
                },
            }

    def csv(self, stream):
        with self.lock:
            rows = tuple(self.states if stream == 'telemetry' else self.transitions)
        fields = STATE_COLUMNS if stream == 'telemetry' else TRANSITION_COLUMNS
        with StringIO(newline='') as buffer:
            writer = csv.DictWriter(buffer, fields, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(rows)
            return CsvAttachment(f'visionboat-{stream}-{self.run_id}.csv', buffer.getvalue().encode('utf-8'))

    def latest_imu_fields(self, now_ms=None):
        """Return the latest IMU and magnetometer axes and ages without blocking."""
        with self.lock:
            now = self.clock() if now_ms is None else now_ms
            data = {}
            if self.imu:
                stamp, accel, gyro = self.imu
                data['imu_age_ms'] = round(max(0.0, now - stamp), 2)
                for axis in 'xyz':
                    data[f'accel_{axis}_mps2'] = accel[axis]
                    data[f'gyro_{axis}_dps'] = gyro[axis]
            if self.mag:
                stamp, axes = self.mag
                if 'imu_age_ms' not in data:
                    data['imu_age_ms'] = round(max(0.0, now - stamp), 2)
                for axis in 'xyz':
                    data[f'mag_{axis}_ut'] = axes[axis]
            return data

    def close(self):
        self.archive.close()
