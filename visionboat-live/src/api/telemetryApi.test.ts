import { test } from 'node:test';
import assert from 'node:assert/strict';
import { currentPoseSource, parseTelemetry } from './telemetryApi';

const source = {
  mode: 'esp32',
  source: 'predicted',
  pose: { x_m: 0.15, y_m: -0.05, yaw_deg: 179, speed_mps: null, yaw_rate_dps: 3 },
  raw_pose: { x_m: 0.14, y_m: -0.05, yaw_deg: -179 },
  target: { x_m: 0, y_m: 0 },
  vision_age_ms: 120,
  imu_age_ms: 4,
  skew_ms: -10,
  position_residual_m: 0.01,
  yaw_residual_deg: -2,
  recording: { state_rows: 3, transition_rows: 2 },
  history: [{ t_ms: 10, x_m: 0.15, y_m: -0.05, raw_x_m: 0.14, raw_y_m: -0.05, throttle_pct: -60, steering: -0.3 }],
};

test('live telemetry preserves missing speed, negative thrust and the raw pose', () => {
  const reading = parseTelemetry(source);
  assert.equal(reading.pose?.speed_mps, null);
  assert.equal(reading.history[0].throttle_pct, -60);
  assert.equal(reading.raw_pose?.yaw_deg, -179);
  assert.deepEqual(reading.target, { x_m: 0, y_m: 0 });
});

test('display stops prediction at 250ms and raw camera pose at 1 second', () => {
  const reading = parseTelemetry(source);
  assert.equal(currentPoseSource(reading, 240, 4), 'predicted');
  assert.equal(currentPoseSource(reading, 250, 4), 'stale');
  assert.equal(currentPoseSource(reading, 120, 250), 'stale');
  assert.equal(currentPoseSource({ ...reading, source: 'camera' }, 999, null), 'camera');
  assert.equal(currentPoseSource({ ...reading, source: 'camera' }, 1000, null), 'stale');
});

test('rejects malformed coordinates and sample time', () => {
  assert.throws(() => parseTelemetry({ ...source, target: { x_m: Infinity, y_m: 0 } }));
  assert.throws(() => parseTelemetry({ ...source, imu_age_ms: -1 }));
  assert.throws(() => parseTelemetry({ ...source, recording: { state_rows: 3.5, transition_rows: 0 } }));
});
