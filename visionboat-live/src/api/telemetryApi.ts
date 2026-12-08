export type PoseSource = 'waiting' | 'camera' | 'fused' | 'predicted' | 'imu_fallback' | 'stale';

export interface PoolPoint {
  x_m: number;
  y_m: number;
}

export interface CameraPose extends PoolPoint {
  yaw_deg: number;
}

export interface FusedPose extends CameraPose {
  speed_mps: number | null;
  yaw_rate_dps: number | null;
}

export interface TelemetryPoint {
  t_ms: number;
  raw_x_m: number | null;
  raw_y_m: number | null;
  fused_x_m: number | null;
  fused_y_m: number | null;
  speed_mps: number | null;
  yaw_rate_dps: number | null;
  position_residual_m: number | null;
  yaw_residual_deg: number | null;
  throttle_pct: number | null;
  steering: number | null;
}

export interface LiveTelemetry {
  mode: 'mock' | 'esp32';
  source: PoseSource;
  pose: FusedPose | null;
  velocity_xy_mps?: [number, number] | null;
  pos_sigma_m?: number | null;
  raw_pose: CameraPose | null;
  target: PoolPoint | null;
  vision_age_ms: number | null;
  imu_age_ms: number | null;
  skew_ms: number | null;
  position_residual_m: number | null;
  yaw_residual_deg: number | null;
  history: TelemetryPoint[];
  recording: { state_rows: number; transition_rows: number };
}

function object(value: unknown): Record<string, unknown> {
  if (typeof value !== 'object' || !value || Array.isArray(value)) throw new Error('잘못된 텔레메트리 응답');
  return value as Record<string, unknown>;
}

function number(value: unknown): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) throw new Error('잘못된 텔레메트리 값');
  return value;
}

function nullable(value: unknown): number | null {
  return value == null ? null : number(value);
}

function age(value: unknown): number | null {
  const elapsed = nullable(value);
  if (elapsed !== null && elapsed < 0) throw new Error('잘못된 샘플 경과');
  return elapsed;
}

function count(value: unknown): number {
  const n = number(value);
  if (n < 0 || !Number.isSafeInteger(n)) throw new Error('잘못된 기록 건수');
  return n;
}

function point(data: Record<string, unknown>): PoolPoint {
  return { x_m: number(data.x_m), y_m: number(data.y_m) };
}

function cameraPose(data: Record<string, unknown>): CameraPose {
  return { ...point(data), yaw_deg: number(data.yaw_deg) };
}

function fusedPose(data: Record<string, unknown>): FusedPose {
  return { ...cameraPose(data), speed_mps: nullable(data.speed_mps), yaw_rate_dps: nullable(data.yaw_rate_dps) };
}

function historyPoint(value: unknown): TelemetryPoint {
  const data = object(value);
  return {
    t_ms: number(data.t_ms),
    raw_x_m: nullable(data.raw_x_m ?? data.x_m),
    raw_y_m: nullable(data.raw_y_m ?? data.y_m),
    fused_x_m: nullable(data.fused_x_m),
    fused_y_m: nullable(data.fused_y_m),
    speed_mps: nullable(data.speed_mps),
    yaw_rate_dps: nullable(data.yaw_rate_dps),
    position_residual_m: nullable(data.position_residual_m),
    yaw_residual_deg: nullable(data.yaw_residual_deg),
    throttle_pct: nullable(data.throttle_pct),
    steering: nullable(data.steering),
  };
}

export function parseTelemetry(value: unknown): LiveTelemetry {
  const data = object(value);
  const { source, mode, history } = data;
  if (source !== 'waiting' && source !== 'camera' && source !== 'fused' && source !== 'predicted' && source !== 'imu_fallback' && source !== 'stale') {
    throw new Error('알 수 없는 위치 출처');
  }
  if (mode !== 'mock' && mode !== 'esp32') throw new Error('알 수 없는 장치 모드');
  if (!Array.isArray(history)) throw new Error('경로 기록이 없습니다');
    const velRaw = data.velocity_xy_mps;
    const velocity_xy_mps: [number, number] | null =
      Array.isArray(velRaw) &&
      velRaw.length === 2 &&
      typeof velRaw[0] === 'number' &&
      Number.isFinite(velRaw[0]) &&
      typeof velRaw[1] === 'number' &&
      Number.isFinite(velRaw[1])
        ? [velRaw[0], velRaw[1]]
        : null;
    const pos_sigma_m = nullable(data.pos_sigma_m);
    const recording = object(data.recording);
  return {
    source,
    mode,
    pose: data.pose === null ? null : fusedPose(object(data.pose)),
    velocity_xy_mps,
    pos_sigma_m,
    raw_pose: data.raw_pose === null ? null : cameraPose(object(data.raw_pose)),
    target: data.target === null ? null : point(object(data.target)),
    vision_age_ms: age(data.vision_age_ms),
    imu_age_ms: age(data.imu_age_ms),
    skew_ms: nullable(data.skew_ms),
    position_residual_m: nullable(data.position_residual_m),
    yaw_residual_deg: nullable(data.yaw_residual_deg),
    history: history.slice(-120).map(historyPoint),
    recording: { state_rows: count(recording.state_rows), transition_rows: count(recording.transition_rows) },
  };
}

export const DISPLAY_MAX_AGE_MS = 1000;
export const DISPLAY_PREDICTION_AGE_MS = 250;

export function currentPoseSource(feed: LiveTelemetry, visionAge: number | null, imuAge: number | null): PoseSource {
  if (feed.source === 'waiting' || feed.source === 'stale') return feed.source;
  if (feed.source === 'imu_fallback') {
    return imuAge !== null && imuAge >= 0 && imuAge < 500 ? 'imu_fallback' : 'stale';
  }
  if (visionAge === null || visionAge < 0 || visionAge >= DISPLAY_MAX_AGE_MS) return 'stale';
  if (feed.source === 'predicted' && (imuAge === null || imuAge < 0 || imuAge >= DISPLAY_PREDICTION_AGE_MS ||
      visionAge >= DISPLAY_PREDICTION_AGE_MS)) return 'stale';
  return feed.source;
}
