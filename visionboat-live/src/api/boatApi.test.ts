import test from 'node:test';
import assert from 'node:assert/strict';
import {
  ApiProtocolError,
  ApiRequestError,
  BoatApiClient,
  actuatorsToOutput,
  imuFreshness,
  isDirectionReversal,
  neutralWaitRemainingMs,
  parseArmResult,
  parseBoatLimits,
  parseBoatStatus,
  reverseCapability,
  toControlCommand,
  type BoatImu,
  type BoatStatus,
  type FetchLike,
} from './boatApi';

const SESSION = '0123456789abcdef0123456789abcdef';
const limits = { min_throttle_pct: 70, max_throttle_pct: 100, watchdog_ms: 500 };
const reverseLimits = { ...limits, reverse_supported: true, min_reverse_throttle_pct: 30, max_reverse_throttle_pct: 100, direction_change_delay_ms: 300 };
function status(): BoatStatus {
  return { state: 'stopped', stop_reason: 'boot', uptime_ms: 0, last_seq: null, output: { steering: 0, throttle_pct: 0 }, limits: { ...limits }, imu: null };
}
const imu: BoatImu = {
  sample_age_ms: 190,
  accel_mps2: { x: 0, y: 0, z: 9.81 },
  gyro_dps: { x: 0, y: 0, z: 0 },
  mag_ut: { x: 10, y: -5, z: 40 },
  mag_sample_age_ms: 5,
};
function json(body: unknown, status = 200) { return new Response(JSON.stringify(body), { status, headers: { 'Content-Type': 'application/json' } }); }

test('forward output preserves rudder sign and explicit zero', () => {
  assert.deepEqual(actuatorsToOutput({ throttle: 0.7, rudderDeg: 17.5 }, limits), { steering: 0.5, throttle_pct: 70 });
  assert.deepEqual(actuatorsToOutput({ throttle: 0, rudderDeg: -35 }, limits), { steering: -1, throttle_pct: 0 });
});

test('unsupported reverse and too-small positive throttle are rejected without boosting', () => {
  assert.throws(() => actuatorsToOutput({ throttle: -0.1, rudderDeg: 0 }, limits), ApiProtocolError);
  assert.throws(() => actuatorsToOutput({ throttle: 0.699, rudderDeg: 0 }, limits), /전진 출력/);
  assert.throws(() => actuatorsToOutput({ throttle: 0.001, rudderDeg: 0 }, limits), /전진 출력/);
  assert.throws(() => actuatorsToOutput({ throttle: 0.95, rudderDeg: 0 }, { ...limits, max_throttle_pct: 90 }), ApiProtocolError);
});

test('nonfinite controls, steering outside calibrated range and inverted limits fail', () => {
  for (const bad of [NaN, Infinity, -Infinity]) assert.throws(() => actuatorsToOutput({ throttle: bad, rudderDeg: 0 }, limits), ApiProtocolError);
  assert.throws(() => actuatorsToOutput({ throttle: 0, rudderDeg: 36 }, limits), ApiProtocolError);
  assert.throws(() => actuatorsToOutput({ throttle: 0, rudderDeg: 0 }, { ...limits, min_throttle_pct: 100, max_throttle_pct: 50 }), ApiProtocolError);
});

test('decimal binary representation does not reject a reported integer throttle boundary', () => {
  assert.deepEqual(actuatorsToOutput({ throttle: 0.58, rudderDeg: 0 }, { ...limits, min_throttle_pct: 58 }), { steering: 0, throttle_pct: 58 });
});

test('command session and uint32 sequence limits are enforced', () => {
  const command = toControlCommand({ throttle: 1, rudderDeg: 0 }, limits, SESSION, 0xffff_ffff);
  assert.equal(command.seq, 0xffff_ffff);
  assert.throws(() => toControlCommand({ throttle: 0, rudderDeg: 0 }, limits, SESSION, 0x1_0000_0000), ApiProtocolError);
  assert.throws(() => toControlCommand({ throttle: 0, rudderDeg: 0 }, limits, SESSION, 0), ApiProtocolError);
  assert.throws(() => parseArmResult({ session_id: 'old-session', watchdog_ms: 500 }), ApiProtocolError);
  assert.throws(() => parseArmResult({ session_id: SESSION, watchdog_ms: 0 }), ApiProtocolError);
});

test('status accepts nullable fault output and missing IMU without making synthetic values', () => {
  const fault = parseBoatStatus({ ...status(), state: 'fault', stop_reason: 'fault', output: null });
  assert.equal(fault.output, null);
  assert.equal(fault.imu, null);
  assert.deepEqual(imuFreshness(null), { accel: null, gyro: null, mag: null, validAccelGyro: false, validMag: false, accelGyroAgeMs: null, magAgeMs: null });
  assert.equal('x' in fault, false);
  assert.equal('yawDeg' in fault, false);
});

test('status rejects missing fields, unknown pose fields and impossible schema values', () => {
  assert.throws(() => parseBoatStatus({ state: 'stopped' }), ApiProtocolError);
  assert.throws(() => parseBoatStatus({ ...status(), boat_x_m: 1 }), ApiProtocolError);
  assert.throws(() => parseBoatStatus({ ...status(), state: 'armed', stop_reason: 'boot' }), ApiProtocolError);
  assert.throws(() => parseBoatStatus({ ...status(), output: { steering: 0, throttle_pct: -1 } }), ApiProtocolError);
  assert.throws(() => parseBoatStatus({ ...status(), last_seq: -1 }), ApiProtocolError);
});

test('accelerometer and magnetometer freshness are evaluated separately', () => {
  const data = parseBoatStatus({ ...status(), imu }).imu;
  const reading = imuFreshness(data, 15);
  assert.equal(reading.validAccelGyro, false);
  assert.equal(reading.accelGyroAgeMs, 205);
  assert.equal(reading.accel, null);
  assert.equal(reading.gyro, null);
  assert.equal(reading.validMag, true);
  assert.deepEqual(reading.mag, imu.mag_ut);
  assert.equal(imuFreshness(data, 201).validMag, false);
});

test('optional magnetometer requires its own age and finite axes', () => {
  const noMag = { sample_age_ms: 0, accel_mps2: imu.accel_mps2, gyro_dps: imu.gyro_dps };
  assert.equal(imuFreshness(parseBoatStatus({ ...status(), imu: noMag }).imu).validMag, false);
  assert.throws(() => parseBoatStatus({ ...status(), imu: { ...noMag, mag_ut: imu.mag_ut } }), ApiProtocolError);
  assert.throws(() => parseBoatStatus({ ...status(), imu: { ...imu, mag_sample_age_ms: -1 } }), ApiProtocolError);
  assert.throws(() => parseBoatStatus({ ...status(), imu: { ...imu, gyro_dps: { x: NaN, y: 0, z: 0 } } }), ApiProtocolError);
});

test('client sends one same-origin command without credentials in request body', async () => {
  const requests: Array<{ path: string; init?: RequestInit }> = [];
  const fetcher: FetchLike = async (path, init) => { requests.push({ path, init }); return json({ seq: 1, output: { steering: 0.5, throttle_pct: 70 } }); };
  const client = new BoatApiClient({ fetch: fetcher });
  const command = toControlCommand({ throttle: 0.7, rudderDeg: 17.5 }, limits, SESSION, 1);
  assert.deepEqual(await client.control(command), { seq: 1, output: { steering: 0.5, throttle_pct: 70 } });
  assert.equal(requests.length, 1);
  assert.equal(requests[0].path, '/api/boat/control');
  assert.equal(requests[0].init?.cache, 'no-store');
  assert.equal(requests[0].init?.redirect, 'error');
  assert.deepEqual(JSON.parse(String(requests[0].init?.body)), command);
  assert.equal('Authorization' in (requests[0].init?.headers ?? {}), false);
  assert.throws(() => new BoatApiClient({ basePath: 'https://unrelated.example/api' }), TypeError);
});

test('stale or changed ACK is rejected rather than confirmed', async () => {
  let calls = 0;
  const client = new BoatApiClient({ fetch: async () => { calls++; return json({ seq: 99, output: { steering: 0, throttle_pct: 0 } }); } });
  const command = toControlCommand({ throttle: 0, rudderDeg: 0 }, limits, SESSION, 1);
  await assert.rejects(client.control(command), /ACK/);
  assert.equal(calls, 1);
});

test('409 conflict is surfaced and a mutation is never retried', async () => {
  let calls = 0;
  const client = new BoatApiClient({ fetch: async () => { calls++; return json({ code: 'invalid_session', message: '세션 만료' }, 409); } });
  await assert.rejects(client.control(toControlCommand({ throttle: 0, rudderDeg: 0 }, limits, SESSION, 1)), (error: unknown) => error instanceof ApiRequestError && error.status === 409 && error.code === 'invalid_session');
  assert.equal(calls, 1);
});

test('fetch timeout aborts the request once', async () => {
  let calls = 0;
  const client = new BoatApiClient({ timeoutMs: 15, fetch: async (_path, init) => {
    calls++;
    return await new Promise<Response>((_resolve, reject) => init?.signal?.addEventListener('abort', () => reject(init.signal?.reason), { once: true }));
  } });
  await assert.rejects(client.status(), (error: unknown) => error instanceof DOMException && error.name === 'TimeoutError');
  assert.equal(calls, 1);
});

test('caller cancellation propagates and stop accepts exact 204 without JSON', async () => {
  const controller = new AbortController();
  controller.abort(new DOMException('cancelled', 'AbortError'));
  const client = new BoatApiClient({ fetch: async (_path, init) => { if (init?.signal?.aborted) throw init.signal.reason; return new Response(null, { status: 204 }); } });
  await assert.rejects(client.status(controller.signal), (error: unknown) => error instanceof DOMException && error.name === 'AbortError');
  assert.equal(await client.stop(), undefined);
});

test('bridge metadata explicitly distinguishes mock and hardware modes', async () => {
  const client = new BoatApiClient({ fetch: async () => json({ mode: 'mock', configured: true, pantilt_mode: 'mock', pantilt_configured: true }) });
  assert.deepEqual(await client.connection(), { mode: 'mock', configured: true, pantilt_mode: 'mock', pantilt_configured: true });
});

test('pan tilt state remains commanded data and changed set ACK is rejected', async () => {
  const state = { connected: true, pan_deg: 90, tilt_deg: 90, limits: { pan_min_deg: 45, pan_max_deg: 135, tilt_min_deg: 0, tilt_max_deg: 180 }, feedback: 'commanded', mode: 'mock' };
  let calls = 0;
  const client = new BoatApiClient({ fetch: async (path) => {
    calls++;
    return json(path.endsWith('/connect') ? { ...state, session: 'pan-session' } : state);
  } });
  const connected = await client.connectPanTilt();
  assert.equal(connected.feedback, 'commanded');
  assert.equal(connected.session, 'pan-session');
  await assert.rejects(client.setPanTilt('pan-session', 100, 90), /ACK/);
  assert.equal(calls, 2);
});

test('v0.3 accepts signed throttle only with advertised reverse capability', () => {
  const next = parseBoatStatus({ ...status(), api_version: '0.3.0', limits: reverseLimits, state: 'armed', stop_reason: null, output: { steering: 0.25, throttle_pct: -45 } });
  assert.equal(next.output?.throttle_pct, -45);
  assert.deepEqual(reverseCapability(next), { supported: true, minThrottlePct: 30, maxThrottlePct: 100, directionChangeDelayMs: 300 });
  assert.throws(() => parseBoatStatus({ ...status(), limits: reverseLimits }), /v0.3.0/);
  assert.throws(() => parseBoatStatus({ ...status(), api_version: '0.2.0', limits: reverseLimits }), /v0.3.0/);
  assert.throws(() => parseBoatStatus({ ...status(), api_version: '0.3.0', output: { steering: 0, throttle_pct: -45 } }), ApiProtocolError);
});

test('legacy and reverse-disabled statuses stay forward-only', () => {
  assert.equal(reverseCapability(parseBoatStatus(status())).supported, false);
  const disabled = parseBoatStatus({ ...status(), api_version: '0.3.0', limits: { ...reverseLimits, reverse_supported: false } });
  assert.equal(reverseCapability(disabled).supported, false);
  assert.throws(() => toControlCommand({ throttle: -0.3, rudderDeg: 0 }, disabled.limits, SESSION, 1, disabled.api_version), /후진 지원/);
  assert.throws(() => toControlCommand({ throttle: -0.3, rudderDeg: 0 }, reverseLimits, SESSION, 1), /후진 지원/);
});

test('signed mapping preserves output and enforces reverse-specific minimum and maximum', () => {
  assert.deepEqual(toControlCommand({ throttle: -0.3, rudderDeg: 35 }, reverseLimits, SESSION, 1, '0.3.0'), { session_id: SESSION, seq: 1, steering: 1, throttle_pct: -30 });
  assert.equal(toControlCommand({ throttle: -1, rudderDeg: 0 }, reverseLimits, SESSION, 1, '0.3.0').throttle_pct, -100);
  assert.throws(() => toControlCommand({ throttle: -0.299, rudderDeg: 0 }, reverseLimits, SESSION, 1, '0.3.0'), /후진 출력 크기/);
  assert.throws(() => toControlCommand({ throttle: -0.61, rudderDeg: 0 }, { ...reverseLimits, max_reverse_throttle_pct: 60 }, SESSION, 1, '0.3.0'), /후진 출력 크기/);
  assert.throws(() => toControlCommand({ throttle: -1.01, rudderDeg: 0 }, reverseLimits, SESSION, 1, '0.3.0'), ApiProtocolError);
  assert.throws(() => toControlCommand({ throttle: 0.5, rudderDeg: 0 }, reverseLimits, SESSION, 1, '0.3.0'), /전진 출력/);
});

test('reverse capability requires complete and ordered integer limits', () => {
  assert.throws(() => parseBoatLimits({ ...limits, reverse_supported: true }), ApiProtocolError);
  assert.throws(() => parseBoatLimits({ ...limits, reverse_supported: true, min_reverse_throttle_pct: 30 }), ApiProtocolError);
  assert.deepEqual(parseBoatLimits({ ...limits, reverse_supported: false, direction_change_delay_ms: 300 }), { ...limits, reverse_supported: false, direction_change_delay_ms: 300 });
  assert.throws(() => parseBoatLimits({ ...reverseLimits, min_reverse_throttle_pct: 0 }), ApiProtocolError);
  assert.throws(() => parseBoatLimits({ ...reverseLimits, min_reverse_throttle_pct: 80, max_reverse_throttle_pct: 50 }), ApiProtocolError);
  assert.throws(() => parseBoatLimits({ ...reverseLimits, direction_change_delay_ms: -1 }), ApiProtocolError);
  assert.throws(() => parseBoatLimits({ ...reverseLimits, direction_change_delay_ms: 2.5 }), ApiProtocolError);
  assert.throws(() => parseBoatStatus({ ...status(), api_version: 'future' }), ApiProtocolError);
});

test('reversal helper requires sign change and neutral delay counts from ACK once', () => {
  assert.equal(isDirectionReversal(70, -30), true);
  assert.equal(isDirectionReversal(-30, 70), true);
  assert.equal(isDirectionReversal(0, -30), false);
  assert.equal(isDirectionReversal(-30, -70), false);
  assert.equal(neutralWaitRemainingMs(reverseLimits, 1000, 1000), 300);
  assert.equal(neutralWaitRemainingMs(reverseLimits, 1000, 1125), 175);
  assert.equal(neutralWaitRemainingMs(reverseLimits, 1000, 1300), 0);
  assert.equal(neutralWaitRemainingMs(reverseLimits, 1000, 1500), 0);
  assert.throws(() => neutralWaitRemainingMs(reverseLimits, 1000, 999), ApiProtocolError);
});

test('client refuses negative output before status capability was observed', async () => {
  let calls = 0;
  const client = new BoatApiClient({ fetch: async () => { calls++; return json({}); } });
  await assert.rejects(client.control({ session_id: SESSION, seq: 1, steering: 0, throttle_pct: -30 }), ApiProtocolError);
  assert.equal(calls, 0);
});

test('v0.3 client validates a negative command ACK after status negotiation', async () => {
  const requests: string[] = [];
  const client = new BoatApiClient({ fetch: async (path) => {
    requests.push(path);
    return path.endsWith('/status') ? json({ ...status(), api_version: '0.3.0', limits: reverseLimits }) : json({ seq: 1, output: { steering: -0.5, throttle_pct: -30 } });
  } });
  await client.status();
  const command = toControlCommand({ throttle: -0.3, rudderDeg: -17.5 }, reverseLimits, SESSION, 1, '0.3.0');
  assert.deepEqual(await client.control(command), { seq: 1, output: { steering: -0.5, throttle_pct: -30 } });
  assert.deepEqual(requests, ['/api/boat/status', '/api/boat/control']);
});

test('direction-change neutral refusal is surfaced without replaying a reverse command', async () => {
  let mutations = 0;
  const client = new BoatApiClient({ fetch: async path => {
    if (path.endsWith('/status')) return json({ ...status(), api_version: '0.3.0', limits: reverseLimits });
    mutations++;
    return json({ code: 'direction_change_requires_neutral', message: '중립 대기 필요' }, 409);
  } });
  await client.status();
  await assert.rejects(client.control(toControlCommand({ throttle: -0.3, rudderDeg: 0 }, reverseLimits, SESSION, 1, '0.3.0')), (error: unknown) => error instanceof ApiRequestError && error.code === 'direction_change_requires_neutral');
  assert.equal(mutations, 1);
});
