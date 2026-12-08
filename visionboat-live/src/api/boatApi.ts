import type { BoatActuators } from '../types/telemetry';

export interface AxisValues { x: number; y: number; z: number }
export interface BoatOutput { steering: number; throttle_pct: number }
export type BoatApiVersion = '0.2.0' | '0.3.0';
export interface BoatLimits {
  min_throttle_pct: number;
  max_throttle_pct: number;
  watchdog_ms: number;
  reverse_supported?: boolean;
  min_reverse_throttle_pct?: number;
  max_reverse_throttle_pct?: number;
  direction_change_delay_ms?: number;
}
export interface BoatImu {
  sample_age_ms: number;
  accel_mps2: AxisValues;
  gyro_dps: AxisValues;
  mag_ut?: AxisValues;
  mag_sample_age_ms?: number;
}
export type BoatState = 'stopped' | 'armed' | 'fault';
export type BoatStopReason = 'boot' | 'requested' | 'watchdog_timeout' | 'wifi_lost' | 'fault' | null;
export interface BoatStatus {
  api_version?: BoatApiVersion;
  state: BoatState;
  stop_reason: BoatStopReason;
  uptime_ms: number;
  last_seq: number | null;
  output: BoatOutput | null;
  limits: BoatLimits;
  imu: BoatImu | null;
}
export interface BoatArmResult { session_id: string; watchdog_ms: number }
export interface BoatControlCommand extends BoatOutput { session_id: string; seq: number }
export interface BoatControlResult { seq: number; output: BoatOutput }
export type PanTiltMode = 'mock' | 'pi' | 'local';
function isPanTiltMode(value: unknown): value is PanTiltMode {
  return value === 'mock' || value === 'pi' || value === 'local';
}
export interface ApiConnection {
  mode: 'mock' | 'esp32';
  configured: boolean;
  pantilt_mode: PanTiltMode;
  pantilt_configured: boolean;
}
export interface PanTiltLimits {
  pan_min_deg: number;
  pan_max_deg: number;
  tilt_min_deg: number;
  tilt_max_deg: number;
}
export interface PanTiltStatus {
  connected: boolean;
  pan_deg: number;
  tilt_deg: number;
  limits: PanTiltLimits;
  feedback: 'commanded';
  mode: PanTiltMode;
}
export interface PanTiltConnection extends PanTiltStatus { session: string }
export interface ImuReading {
  accel: AxisValues | null;
  gyro: AxisValues | null;
  mag: AxisValues | null;
  validAccelGyro: boolean;
  validMag: boolean;
  accelGyroAgeMs: number | null;
  magAgeMs: number | null;
}
export interface ReverseCapability {
  supported: boolean;
  minThrottlePct: number;
  maxThrottlePct: number;
  directionChangeDelayMs: number;
}

const MAX_SEQUENCE = 0xffff_ffff;
const MAX_RESPONSE_LENGTH = 65_536;
const STOP_REASONS = new Set<unknown>(['boot', 'requested', 'watchdog_timeout', 'wifi_lost', 'fault', null]);

export class ApiProtocolError extends Error {
  constructor(message: string) { super(message); this.name = 'ApiProtocolError'; }
}
export class ApiRequestError extends Error {
  constructor(message: string, readonly status: number, readonly code: string) {
    super(message); this.name = 'ApiRequestError';
  }
}

function record(value: unknown, context: string): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) throw new ApiProtocolError(`${context}: 객체 응답이 필요해.`);
  return value as Record<string, unknown>;
}
function exactKeys(value: Record<string, unknown>, required: string[], optional: string[] = []): void {
  if (required.some(key => !(key in value)) || Object.keys(value).some(key => !required.includes(key) && !optional.includes(key))) {
    throw new ApiProtocolError('API 응답 필드가 명세와 달라.');
  }
}
function finite(value: unknown, name: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) throw new ApiProtocolError(`${name}: 유한한 숫자가 필요해.`);
  return value;
}
function integer(value: unknown, name: string, min = 0, max = Number.MAX_SAFE_INTEGER): number {
  if (typeof value !== 'number' || !Number.isSafeInteger(value) || value < min || value > max) {
    throw new ApiProtocolError(`${name}: ${min} 이상 ${max} 이하 정수가 필요해.`);
  }
  return value;
}
function bounded(value: unknown, name: string, min: number, max: number): number {
  const result = finite(value, name);
  if (result < min || result > max) throw new ApiProtocolError(`${name}: ${min}~${max} 범위를 벗어났어.`);
  return result;
}
function bool(value: unknown, name: string): boolean {
  if (typeof value !== 'boolean') throw new ApiProtocolError(`${name}: boolean 값이 필요해.`);
  return value;
}
function session(value: unknown): string {
  if (typeof value !== 'string' || !/^[0-9a-f]{32}$/.test(value)) throw new ApiProtocolError('유효한 보트 세션 ID가 아니야.');
  return value;
}
function axis(value: unknown): AxisValues {
  const obj = record(value, 'IMU 축'); exactKeys(obj, ['x', 'y', 'z']);
  return { x: finite(obj.x, 'x'), y: finite(obj.y, 'y'), z: finite(obj.z, 'z') };
}
export function parseBoatOutput(value: unknown, allowReverse = false): BoatOutput {
  const obj = record(value, '보트 출력'); exactKeys(obj, ['steering', 'throttle_pct']);
  return { steering: bounded(obj.steering, 'steering', -1, 1), throttle_pct: integer(obj.throttle_pct, 'throttle_pct', allowReverse ? -100 : 0, 100) };
}
export function parseBoatLimits(value: unknown): BoatLimits {
  const obj = record(value, '보트 출력 한계'); exactKeys(obj, ['min_throttle_pct', 'max_throttle_pct', 'watchdog_ms'], ['reverse_supported', 'min_reverse_throttle_pct', 'max_reverse_throttle_pct', 'direction_change_delay_ms']);
  const min = integer(obj.min_throttle_pct, 'min_throttle_pct', 1, 100);
  const max = integer(obj.max_throttle_pct, 'max_throttle_pct', min, 100);
  const result: BoatLimits = { min_throttle_pct: min, max_throttle_pct: max, watchdog_ms: integer(obj.watchdog_ms, 'watchdog_ms', 1) };
  if ('reverse_supported' in obj) result.reverse_supported = bool(obj.reverse_supported, 'reverse_supported');
  const reverseFields = ['min_reverse_throttle_pct', 'max_reverse_throttle_pct', 'direction_change_delay_ms'];
  if (result.reverse_supported && !reverseFields.every(key => key in obj)) throw new ApiProtocolError('후진 지원 장치는 후진 출력 범위와 반전 대기 시간을 보고해야 해.');
  if ('min_reverse_throttle_pct' in obj) result.min_reverse_throttle_pct = integer(obj.min_reverse_throttle_pct, 'min_reverse_throttle_pct', 1, 100);
  if ('max_reverse_throttle_pct' in obj) result.max_reverse_throttle_pct = integer(obj.max_reverse_throttle_pct, 'max_reverse_throttle_pct', result.min_reverse_throttle_pct ?? 1, 100);
  if ('direction_change_delay_ms' in obj) result.direction_change_delay_ms = integer(obj.direction_change_delay_ms, 'direction_change_delay_ms', 0);
  return result;
}
export function parseBoatStatus(value: unknown): BoatStatus {
  const obj = record(value, '보트 상태'); exactKeys(obj, ['state', 'stop_reason', 'uptime_ms', 'last_seq', 'output', 'limits', 'imu'], ['api_version']);
  if ('api_version' in obj && obj.api_version !== '0.2.0' && obj.api_version !== '0.3.0') throw new ApiProtocolError('지원하지 않는 보트 API 버전이야.');
  const limits = parseBoatLimits(obj.limits);
  if (limits.reverse_supported && obj.api_version !== '0.3.0') throw new ApiProtocolError('후진 지원은 API v0.3.0을 명시해야 해.');
  if (!['stopped', 'armed', 'fault'].includes(obj.state as string)) throw new ApiProtocolError('알 수 없는 보트 상태야.');
  if (!STOP_REASONS.has(obj.stop_reason) || (obj.state === 'armed' && obj.stop_reason !== null)) throw new ApiProtocolError('정지 사유와 보트 상태가 맞지 않아.');
  let imu: BoatImu | null = null;
  if (obj.imu !== null) {
    const raw = record(obj.imu, 'IMU'); exactKeys(raw, ['sample_age_ms', 'accel_mps2', 'gyro_dps'], ['mag_ut', 'mag_sample_age_ms']);
    if (('mag_ut' in raw) !== ('mag_sample_age_ms' in raw)) throw new ApiProtocolError('지자기와 샘플 나이는 함께 있어야 해.');
    imu = { sample_age_ms: integer(raw.sample_age_ms, 'sample_age_ms'), accel_mps2: axis(raw.accel_mps2), gyro_dps: axis(raw.gyro_dps) };
    if ('mag_ut' in raw) { imu.mag_ut = axis(raw.mag_ut); imu.mag_sample_age_ms = integer(raw.mag_sample_age_ms, 'mag_sample_age_ms'); }
  }
  return {
    ...(obj.api_version !== undefined ? { api_version: obj.api_version as BoatApiVersion } : {}),
    state: obj.state as BoatState, stop_reason: obj.stop_reason as BoatStopReason,
    uptime_ms: integer(obj.uptime_ms, 'uptime_ms'), last_seq: obj.last_seq === null ? null : integer(obj.last_seq, 'last_seq', 1, MAX_SEQUENCE),
    output: obj.output === null ? null : parseBoatOutput(obj.output, obj.api_version === '0.3.0' && limits.reverse_supported === true), limits, imu,
  };
}
export function parseArmResult(value: unknown): BoatArmResult {
  const obj = record(value, 'arm'); exactKeys(obj, ['session_id', 'watchdog_ms']);
  return { session_id: session(obj.session_id), watchdog_ms: integer(obj.watchdog_ms, 'watchdog_ms', 1) };
}
export function validateControlCommand(command: BoatControlCommand, allowReverse = false): BoatControlCommand {
  const obj = record(command, 'control'); exactKeys(obj, ['session_id', 'seq', 'steering', 'throttle_pct']);
  return { session_id: session(obj.session_id), seq: integer(obj.seq, 'seq', 1, MAX_SEQUENCE), ...parseBoatOutput({ steering: obj.steering, throttle_pct: obj.throttle_pct }, allowReverse) };
}
export function parseControlResult(value: unknown, expected?: BoatControlCommand, allowReverse = false): BoatControlResult {
  const obj = record(value, 'control ACK'); exactKeys(obj, ['seq', 'output']);
  const result = { seq: integer(obj.seq, 'seq', 1, MAX_SEQUENCE), output: parseBoatOutput(obj.output, allowReverse) };
  if (expected && (result.seq !== expected.seq || Math.abs(result.output.steering - expected.steering) > 1e-6 || result.output.throttle_pct !== expected.throttle_pct)) {
    throw new ApiProtocolError('명령과 ACK의 시퀀스 또는 출력이 일치하지 않아.');
  }
  return result;
}
export function parseApiConnection(value: unknown): ApiConnection {
  const obj = record(value, 'API 연결');
  if ((obj.mode !== 'mock' && obj.mode !== 'esp32') || !isPanTiltMode(obj.pantilt_mode)) throw new ApiProtocolError('알 수 없는 API 연결 모드야.');
  return { mode: obj.mode, configured: bool(obj.configured, 'configured'), pantilt_mode: obj.pantilt_mode, pantilt_configured: bool(obj.pantilt_configured, 'pantilt_configured') };
}
function panTiltLimits(value: unknown): PanTiltLimits {
  const obj = record(value, '팬틸트 범위'); exactKeys(obj, ['pan_min_deg', 'pan_max_deg', 'tilt_min_deg', 'tilt_max_deg']);
  const minPan = bounded(obj.pan_min_deg, 'pan_min_deg', 0, 180), maxPan = bounded(obj.pan_max_deg, 'pan_max_deg', minPan, 180);
  const minTilt = bounded(obj.tilt_min_deg, 'tilt_min_deg', 0, 180), maxTilt = bounded(obj.tilt_max_deg, 'tilt_max_deg', minTilt, 180);
  return { pan_min_deg: minPan, pan_max_deg: maxPan, tilt_min_deg: minTilt, tilt_max_deg: maxTilt };
}
export function parsePanTiltStatus(value: unknown): PanTiltStatus {
  const obj = record(value, '팬틸트 상태');
  if (obj.feedback !== 'commanded' || !isPanTiltMode(obj.mode)) throw new ApiProtocolError('팬틸트 응답이 명령값 상태 계약과 달라.');
  const limits = panTiltLimits(obj.limits);
  return { connected: bool(obj.connected, 'connected'), pan_deg: bounded(obj.pan_deg, 'pan_deg', limits.pan_min_deg, limits.pan_max_deg), tilt_deg: bounded(obj.tilt_deg, 'tilt_deg', limits.tilt_min_deg, limits.tilt_max_deg), limits, feedback: 'commanded', mode: obj.mode };
}

/** Reverse is opt-in at both protocol version and reported device capability. */
export function reverseCapability(status: Pick<BoatStatus, 'api_version' | 'limits'>): ReverseCapability {
  const limits = parseBoatLimits(status.limits);
  const supported = status.api_version === '0.3.0' && limits.reverse_supported === true;
  return { supported, minThrottlePct: supported ? limits.min_reverse_throttle_pct! : 0, maxThrottlePct: supported ? limits.max_reverse_throttle_pct! : 0, directionChangeDelayMs: supported ? limits.direction_change_delay_ms! : 0 };
}

export function isDirectionReversal(previousThrottlePct: number, nextThrottlePct: number): boolean {
  const previous = finite(previousThrottlePct, 'previousThrottlePct');
  const next = finite(nextThrottlePct, 'nextThrottlePct');
  return previous !== 0 && next !== 0 && Math.sign(previous) !== Math.sign(next);
}

/** Call only after the neutral command ACK; keep all timestamps in one monotonic clock. */
export function neutralWaitRemainingMs(limits: BoatLimits, neutralAckAtMs: number, nowMs: number): number {
  const validated = parseBoatLimits(limits);
  const ackAt = finite(neutralAckAtMs, 'neutralAckAtMs'), now = finite(nowMs, 'nowMs');
  if (ackAt < 0 || now < ackAt) throw new ApiProtocolError('중립 대기 시각이 올바르지 않아.');
  return Math.max(0, (validated.direction_change_delay_ms ?? 0) - (now - ackAt));
}

/** Reject unsupported reverse/minimum-throttle requests rather than boosting them. */
export function actuatorsToOutput(actuators: BoatActuators, limits: BoatLimits, maxRudderDeg = 35, apiVersion?: BoatApiVersion): BoatOutput {
  const validatedLimits = parseBoatLimits(limits);
  const reverse = reverseCapability({ api_version: apiVersion, limits: validatedLimits });
  if (Number.isFinite(actuators.throttle) && actuators.throttle < 0 && !reverse.supported) throw new ApiProtocolError('이 장치는 API v0.3 후진 지원을 보고하지 않았어. 전진 또는 0%를 선택해줘.');
  const throttle = bounded(actuators.throttle, 'throttle', reverse.supported ? -1 : 0, 1);
  const rudderRange = finite(maxRudderDeg, 'maxRudderDeg');
  if (rudderRange <= 0) throw new ApiProtocolError('방향타 최대 각도는 양수여야 해.');
  const rudder = bounded(actuators.rudderDeg, 'rudderDeg', -rudderRange, rudderRange);
  const percentage = throttle * 100;
  if (throttle > 0 && (percentage + 1e-9 < validatedLimits.min_throttle_pct || percentage - 1e-9 > validatedLimits.max_throttle_pct)) throw new ApiProtocolError(`전진 출력은 0 또는 ${validatedLimits.min_throttle_pct}~${validatedLimits.max_throttle_pct}%로 지정해줘.`);
  if (throttle < 0 && (-percentage + 1e-9 < reverse.minThrottlePct || -percentage - 1e-9 > reverse.maxThrottlePct)) throw new ApiProtocolError(`후진 출력 크기는 ${reverse.minThrottlePct}~${reverse.maxThrottlePct}%로 지정해줘.`);
  return { steering: rudder / rudderRange, throttle_pct: Math.round(percentage) };
}
export function toControlCommand(actuators: BoatActuators, limits: BoatLimits, sessionId: string, seq: number, apiVersion?: BoatApiVersion): BoatControlCommand {
  const reverse = reverseCapability({ api_version: apiVersion, limits });
  return validateControlCommand({ session_id: sessionId, seq, ...actuatorsToOutput(actuators, limits, 35, apiVersion) }, reverse.supported);
}

/** API supplies raw sensor axes only, never position, speed, orientation, or temperature. */
export function imuFreshness(imu: BoatImu | null, additionalAgeMs = 0, maxAgeMs = 200): ImuReading {
  const invalid: ImuReading = { accel: null, gyro: null, mag: null, validAccelGyro: false, validMag: false, accelGyroAgeMs: null, magAgeMs: null };
  if (!imu || !Number.isFinite(additionalAgeMs) || additionalAgeMs < 0 || !Number.isFinite(maxAgeMs) || maxAgeMs < 0) return invalid;
  const accelGyroAgeMs = imu.sample_age_ms + additionalAgeMs;
  const magAgeMs = imu.mag_ut !== undefined && imu.mag_sample_age_ms !== undefined ? imu.mag_sample_age_ms + additionalAgeMs : null;
  const validAccelGyro = accelGyroAgeMs <= maxAgeMs;
  const validMag = magAgeMs !== null && magAgeMs <= maxAgeMs;
  return { accel: validAccelGyro ? imu.accel_mps2 : null, gyro: validAccelGyro ? imu.gyro_dps : null, mag: validMag ? imu.mag_ut! : null, validAccelGyro, validMag, accelGyroAgeMs, magAgeMs };
}

export type FetchLike = (input: string, init?: RequestInit) => Promise<Response>;
export interface BoatApiClientOptions { fetch?: FetchLike; timeoutMs?: number; basePath?: string }

/** Same-origin bridge client. Credentials and hardware destinations stay on the server. */
export class BoatApiClient {
  private readonly fetcher: FetchLike;
  private readonly timeoutMs: number;
  private readonly basePath: string;
  private observedStatus: BoatStatus | null = null;
  constructor(options: BoatApiClientOptions = {}) {
    this.fetcher = options.fetch ?? ((input, init) => fetch(input, init));
    this.timeoutMs = options.timeoutMs ?? 600;
    if (!Number.isFinite(this.timeoutMs) || this.timeoutMs <= 0 || this.timeoutMs > 30_000) throw new RangeError('API timeout must be 1..30000ms');
    this.basePath = (options.basePath ?? '/api').replace(/\/$/, '');
    if (!/^\/[a-zA-Z0-9_/-]*$/.test(this.basePath) || this.basePath.startsWith('//')) throw new TypeError('API bridge must use a same-origin path');
  }
  private async request(path: string, method: 'GET' | 'POST', body: unknown, expectedStatus = 200, signal?: AbortSignal): Promise<unknown> {
    const controller = new AbortController();
    const aborted = () => controller.abort(signal?.reason);
    if (signal?.aborted) aborted(); else signal?.addEventListener('abort', aborted, { once: true });
    const timer = setTimeout(() => controller.abort(new DOMException('API 응답 시간이 초과됐어.', 'TimeoutError')), this.timeoutMs);
    try {
      const response = await this.fetcher(`${this.basePath}${path}`, { method, signal: controller.signal, cache: 'no-store', credentials: 'same-origin', redirect: 'error', headers: method === 'POST' ? { Accept: 'application/json', 'Content-Type': 'application/json' } : { Accept: 'application/json' }, ...(method === 'POST' ? { body: JSON.stringify(body ?? {}) } : {}) });
      if (response.status === expectedStatus && expectedStatus === 204) return undefined;
      const content = await response.text();
      if (content.length > MAX_RESPONSE_LENGTH) throw new ApiProtocolError('API 응답이 허용 크기를 초과했어.');
      let parsed: unknown;
      try { parsed = JSON.parse(content); } catch { throw new ApiProtocolError(`API가 JSON 대신 잘못된 응답을 보냈어. HTTP ${response.status}`); }
      if (response.status !== expectedStatus) {
        const raw = record(parsed, 'API 오류');
        throw new ApiRequestError(typeof raw.message === 'string' ? raw.message : `API 요청 실패 HTTP ${response.status}`, response.status, typeof raw.code === 'string' ? raw.code : 'request_failed');
      }
      return parsed;
    } finally { clearTimeout(timer); signal?.removeEventListener('abort', aborted); }
  }
  async connection(signal?: AbortSignal): Promise<ApiConnection> { return parseApiConnection(await this.request('/connection', 'GET', null, 200, signal)); }
  async status(signal?: AbortSignal): Promise<BoatStatus> {
    const next = parseBoatStatus(await this.request('/boat/status', 'GET', null, 200, signal));
    this.observedStatus = next;
    return next;
  }
  async arm(signal?: AbortSignal): Promise<BoatArmResult> { return parseArmResult(await this.request('/boat/arm', 'POST', {}, 200, signal)); }
  async control(command: BoatControlCommand, signal?: AbortSignal): Promise<BoatControlResult> {
    const reverse = this.observedStatus ? reverseCapability(this.observedStatus).supported : false;
    const validated = validateControlCommand(command, reverse);
    return parseControlResult(await this.request('/boat/control', 'POST', validated, 200, signal), validated, reverse);
  }
  async stop(signal?: AbortSignal): Promise<void> { await this.request('/boat/stop', 'POST', {}, 204, signal); }
  async panTiltStatus(signal?: AbortSignal): Promise<PanTiltStatus> { return parsePanTiltStatus(await this.request('/pantilt/status', 'GET', null, 200, signal)); }
  async connectPanTilt(signal?: AbortSignal): Promise<PanTiltConnection> {
    const raw = record(await this.request('/pantilt/connect', 'POST', {}, 200, signal), '팬틸트 연결');
    if (typeof raw.session !== 'string' || !raw.session || raw.session.length > 256) throw new ApiProtocolError('팬틸트 세션이 유효하지 않아.');
    return { ...parsePanTiltStatus(raw), session: raw.session };
  }
  async setPanTilt(sessionId: string, panDeg: number, tiltDeg: number, signal?: AbortSignal): Promise<PanTiltStatus> {
    if (!sessionId || sessionId.length > 256) throw new ApiProtocolError('팬틸트 연결을 먼저 시작해줘.');
    const pan = bounded(panDeg, 'pan_deg', 0, 180), tilt = bounded(tiltDeg, 'tilt_deg', 0, 180);
    const result = parsePanTiltStatus(await this.request('/pantilt/set', 'POST', { session: sessionId, pan_deg: pan, tilt_deg: tilt }, 200, signal));
    if (Math.abs(result.pan_deg - pan) > 1e-6 || Math.abs(result.tilt_deg - tilt) > 1e-6) throw new ApiProtocolError('팬틸트 명령과 ACK가 일치하지 않아.');
    return result;
  }
  async releasePanTilt(sessionId?: string, signal?: AbortSignal): Promise<PanTiltStatus> {
    return parsePanTiltStatus(await this.request('/pantilt/release', 'POST', sessionId ? { session: sessionId } : {}, 200, signal));
  }
}
