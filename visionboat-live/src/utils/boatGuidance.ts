export type GuidancePhase =
  | 'IDLE'
  | 'ALIGN_TURN'
  | 'APPROACH'
  | 'DECEL_COAST'
  | 'ACTIVE_BRAKE'
  | 'WALL_ESCAPE'
  | 'LOST_HOLD'
  | 'ARRIVED';

export interface GuidanceConfig {
  stopDistM: number;
  slowDistM: number;
  turnThresholdDeg: number;
  kp: number;
  ki: number;
  kd: number;
  maxIntegralDeg: number;
  deadbandDeg: number;
  maxRudderDeg: number;
  minForwardPct: number;
  cruiseForwardPct: number;
  minReversePct: number;
  reverseSupported: boolean;
  pulseMode: boolean;
  pulsePeriodMs: number;
  tankRadiusM: number;
  wallWarnRadiusM: number;
  wallEscapeRadiusM: number;
  maxLossHoldMs: number;
  dragTauSec: number;
  latencySec: number;
  minBurstOnMs: number;
  coastMarginM: number;
  brakeOvershootM: number;
  brakeMinSpeedMps: number;
  reverseDecelMps2: number;
  directionChangeDelayMs: number;
  arriveMaxSpeedMps: number;
  arriveHoldMs: number;
  maxVisionAgeMs: number;
  maxPosSigmaM: number;
}

export const DEFAULT_GUIDANCE_CONFIG: GuidanceConfig = {
  stopDistM: 0.15,
  slowDistM: 0.38,
  turnThresholdDeg: 35,
  kp: 0.85,
  ki: 0.12,
  kd: 0.14,
  maxIntegralDeg: 12.0,
  deadbandDeg: 4.0,
  maxRudderDeg: 35,
  minForwardPct: 70,
  cruiseForwardPct: 70,
  minReversePct: 70,
  reverseSupported: true,
  pulseMode: true,
  pulsePeriodMs: 480,
  tankRadiusM: 0.60,
  wallWarnRadiusM: 0.43,
  wallEscapeRadiusM: 0.50,
  maxLossHoldMs: 1500,
  dragTauSec: 0.55,
  latencySec: 0.12,
  minBurstOnMs: 220,
  coastMarginM: 0.03,
  brakeOvershootM: 0.05,
  brakeMinSpeedMps: 0.14,
  reverseDecelMps2: 0.65,
  directionChangeDelayMs: 500,
  arriveMaxSpeedMps: 0.05,
  arriveHoldMs: 0,
  maxVisionAgeMs: 800,
  maxPosSigmaM: 0.08,
};

export interface GuidanceBoatPose {
  x_m: number;
  y_m: number;
  yaw_deg: number;
  yaw_rate_dps?: number | null;
  vx_mps?: number | null;
  vy_mps?: number | null;
  speed_mps?: number | null;
  pose_source?: string | null;
  vision_age_ms?: number | null;
  pos_sigma_m?: number | null;
}

export interface GuidanceInput {
  boat: GuidanceBoatPose | null;
  target: { x_m: number; y_m: number } | null;
  nowMs: number;
}

export interface GuidanceState {
  phase: GuidancePhase;
  lostSinceMs: number | null;
  prevYawDeg: number | null;
  prevYawMs: number | null;
  integralDegSec: number;
  wallEscapeUntilMs: number | null;
  lastRudderDeg: number;
  prevX?: number | null;
  prevY?: number | null;
  prevPosMs?: number | null;
  neutralSinceMs?: number | null;
  lastThrottleDir?: number;
  brakeUntilMs?: number | null;
  arrivedSinceMs?: number | null;
}

export const INITIAL_GUIDANCE_STATE: GuidanceState = {
  phase: 'IDLE',
  lostSinceMs: null,
  prevYawDeg: null,
  prevYawMs: null,
  integralDegSec: 0,
  wallEscapeUntilMs: null,
  lastRudderDeg: 0,
  prevX: null,
  prevY: null,
  prevPosMs: null,
  neutralSinceMs: null,
  lastThrottleDir: 0,
  brakeUntilMs: null,
  arrivedSinceMs: null,
};

export interface GuidanceOutput {
  throttlePct: number;
  rudderDeg: number;
  phase: GuidancePhase;
  distanceM: number | null;
  remainingDistM: number | null;
  closingSpeedMps: number;
  coastDistM: number;
  headingErrDeg: number | null;
  desiredYawDeg: number | null;
  dutyRatio: number;
  pidTerms: { p: number; i: number; d: number };
  shouldDisengage: boolean;
  reason: string;
  nextState: GuidanceState;
}

const RAD2DEG = 180 / Math.PI;
const DEG2RAD = Math.PI / 180;

function clamp(v: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, v));
}

export function wrapAngleDeg(deg: number): number {
  const wrapped = ((deg + 180) % 360 + 360) % 360 - 180;
  return wrapped === -180 ? 180 : wrapped;
}

function estimateYawRateDps(boat: GuidanceBoatPose, prevState: GuidanceState, nowMs: number): number {
  if (typeof boat.yaw_rate_dps === 'number' && Number.isFinite(boat.yaw_rate_dps)) {
    return clamp(boat.yaw_rate_dps, -180, 180);
  }
  if (prevState.prevYawDeg !== null && prevState.prevYawMs !== null) {
    const dtSec = (nowMs - prevState.prevYawMs) / 1000;
    if (dtSec >= 0.015 && dtSec <= 0.6) {
      const delta = wrapAngleDeg(boat.yaw_deg - prevState.prevYawDeg);
      return clamp(delta / dtSec, -180, 180);
    }
  }
  return 0;
}

function estimateBoatVelocity(
  boat: GuidanceBoatPose,
  prevState: GuidanceState,
  nowMs: number,
): [number, number] {
  if (
    typeof boat.vx_mps === 'number' &&
    Number.isFinite(boat.vx_mps) &&
    typeof boat.vy_mps === 'number' &&
    Number.isFinite(boat.vy_mps)
  ) {
    return [clamp(boat.vx_mps, -1.5, 1.5), clamp(boat.vy_mps, -1.5, 1.5)];
  }
  if (
    prevState.prevX != null &&
    prevState.prevY != null &&
    prevState.prevPosMs != null
  ) {
    const dtSec = (nowMs - prevState.prevPosMs) / 1000;
    if (dtSec >= 0.02 && dtSec <= 0.8) {
      return [
        clamp((boat.x_m - prevState.prevX) / dtSec, -1.5, 1.5),
        clamp((boat.y_m - prevState.prevY) / dtSec, -1.5, 1.5),
      ];
    }
  }
  if (typeof boat.speed_mps === 'number' && Number.isFinite(boat.speed_mps) && boat.speed_mps > 0) {
    const yawRad = boat.yaw_deg * DEG2RAD;
    const spd = clamp(boat.speed_mps, 0, 1.5);
    return [spd * Math.cos(yawRad), spd * Math.sin(yawRad)];
  }
  return [0, 0];
}

function advanceNeutralTracking(
  prevState: GuidanceState,
  throttlePct: number,
  nowMs: number,
): { neutralSinceMs: number | null; lastThrottleDir: number } {
  if (throttlePct !== 0) {
    return { neutralSinceMs: null, lastThrottleDir: Math.sign(throttlePct) };
  }
  return {
    neutralSinceMs: prevState.neutralSinceMs ?? nowMs,
    lastThrottleDir: prevState.lastThrottleDir ?? 0,
  };
}

/**
 * Velocity-aware Marine PID + Burst-and-Coast + Active Brake + Tank-Wall-Shield guidance law
 * tailored for a single-propeller + single-rudder boat inside a 120cm circular tank.
 */
export function computeMarineGuidance(
  input: GuidanceInput,
  prevState: GuidanceState,
  overrides: Partial<GuidanceConfig> = {},
): GuidanceOutput {
  const cfg: GuidanceConfig = { ...DEFAULT_GUIDANCE_CONFIG, ...overrides };
  const { boat, target, nowMs } = input;

  const poseInvalid =
    !boat ||
    !target ||
    !Number.isFinite(boat.x_m) ||
    !Number.isFinite(boat.y_m) ||
    !Number.isFinite(boat.yaw_deg) ||
    !Number.isFinite(target.x_m) ||
    !Number.isFinite(target.y_m) ||
    boat.pose_source === 'imu_fallback' ||
    boat.pose_source === 'waiting' ||
    boat.pose_source === 'stale' ||
    (boat.vision_age_ms != null && boat.vision_age_ms > cfg.maxVisionAgeMs) ||
    (boat.pos_sigma_m != null && boat.pos_sigma_m > cfg.maxPosSigmaM);

  if (poseInvalid || !boat || !target) {
    const lostSinceMs = prevState.lostSinceMs ?? nowMs;
    const lostElapsed = Math.max(0, nowMs - lostSinceMs);
    const shouldDisengage = lostElapsed >= cfg.maxLossHoldMs;
    const nt = advanceNeutralTracking(prevState, 0, nowMs);
    const unsafeReason =
      boat?.pose_source === 'imu_fallback'
        ? '추측(imu_fallback) 구간 진입 — 안전 정지 대기'
        : boat?.pos_sigma_m != null && boat.pos_sigma_m > cfg.maxPosSigmaM
          ? `위치 불확실성 초과(σ=${boat.pos_sigma_m.toFixed(2)}m) — 안전 정지`
          : shouldDisengage
            ? '보트/목표 관측 유실(1.5초 초과)로 정지'
            : '관측 대기 중 (중립 유지)';
    return {
      throttlePct: 0,
      rudderDeg: 0,
      phase: 'LOST_HOLD',
      distanceM: null,
      remainingDistM: null,
      closingSpeedMps: 0,
      coastDistM: 0,
      headingErrDeg: null,
      desiredYawDeg: null,
      dutyRatio: 0,
      pidTerms: { p: 0, i: 0, d: 0 },
      shouldDisengage,
      reason: unsafeReason,
      nextState: {
        ...prevState,
        phase: 'LOST_HOLD',
        lostSinceMs,
        integralDegSec: 0,
        wallEscapeUntilMs: null,
        lastRudderDeg: 0,
        brakeUntilMs: null,
        ...nt,
      },
    };
  }

  const dx = target.x_m - boat.x_m;
  const dy = target.y_m - boat.y_m;
  const dist = Math.hypot(dx, dy);
  const ux = dist > 1e-6 ? dx / dist : Math.cos(boat.yaw_deg * DEG2RAD);
  const uy = dist > 1e-6 ? dy / dist : Math.sin(boat.yaw_deg * DEG2RAD);
  const [vx, vy] = estimateBoatVelocity(boat, prevState, nowMs);
  const hasExplicitVel =
    (typeof boat.vx_mps === 'number' && Number.isFinite(boat.vx_mps) && typeof boat.vy_mps === 'number' && Number.isFinite(boat.vy_mps)) ||
    (typeof boat.speed_mps === 'number' && Number.isFinite(boat.speed_mps));
  const vClose = Math.max(0, vx * ux + vy * uy);
  const dRem = dist - cfg.stopDistM;
  const dCoast = vClose * (cfg.latencySec + cfg.dragTauSec);
  const minFwd = Math.round(clamp(cfg.minForwardPct, 1, 100));
  const cruiseFwd = Math.round(clamp(cfg.cruiseForwardPct, minFwd, 100));
  const minRev = Math.round(clamp(cfg.minReversePct, 1, 100));

  // Soft-stop arrival check: within safety standoff AND residual speed damped.
  if (dist <= cfg.stopDistM) {
    if (!hasExplicitVel || vClose <= cfg.arriveMaxSpeedMps) {
      const nt = advanceNeutralTracking(prevState, 0, nowMs);
      if (hasExplicitVel && cfg.arriveHoldMs > 0) {
        const since = prevState.arrivedSinceMs ?? nowMs;
        const heldMs = Math.max(0, nowMs - since);
        if (heldMs < cfg.arriveHoldMs) {
          return {
            throttlePct: 0,
            rudderDeg: 0,
            phase: 'DECEL_COAST',
            distanceM: dist,
            remainingDistM: Math.max(0, dRem),
            closingSpeedMps: Number(vClose.toFixed(3)),
            coastDistM: Number(dCoast.toFixed(3)),
            headingErrDeg: 0,
            desiredYawDeg: boat.yaw_deg,
            dutyRatio: 0,
            pidTerms: { p: 0, i: 0, d: 0 },
            shouldDisengage: false,
            reason: `정지 안정화 확인 중 (${Math.round(heldMs)}/${Math.round(cfg.arriveHoldMs)}ms)`,
            nextState: {
              phase: 'DECEL_COAST',
              lostSinceMs: null,
              prevYawDeg: boat.yaw_deg,
              prevYawMs: nowMs,
              integralDegSec: 0,
              wallEscapeUntilMs: null,
              lastRudderDeg: 0,
              prevX: boat.x_m,
              prevY: boat.y_m,
              prevPosMs: nowMs,
              brakeUntilMs: null,
              arrivedSinceMs: since,
              ...nt,
            },
          };
        }
      }
      return {
        throttlePct: 0,
        rudderDeg: 0,
        phase: 'ARRIVED',
        distanceM: dist,
        remainingDistM: Math.max(0, dRem),
        closingSpeedMps: Number(vClose.toFixed(3)),
        coastDistM: Number(dCoast.toFixed(3)),
        headingErrDeg: 0,
        desiredYawDeg: boat.yaw_deg,
        dutyRatio: 0,
        pidTerms: { p: 0, i: 0, d: 0 },
        shouldDisengage: true,
        reason: `안전 이격반경(${cfg.stopDistM.toFixed(2)}m) 정지 완료`,
        nextState: {
          phase: 'ARRIVED',
          lostSinceMs: null,
          prevYawDeg: boat.yaw_deg,
          prevYawMs: nowMs,
          integralDegSec: 0,
          wallEscapeUntilMs: null,
          lastRudderDeg: 0,
          prevX: boat.x_m,
          prevY: boat.y_m,
          prevPosMs: nowMs,
          brakeUntilMs: null,
          arrivedSinceMs: prevState.arrivedSinceMs ?? nowMs,
          ...nt,
        },
      };
    }
    const nt = advanceNeutralTracking(prevState, 0, nowMs);
    return {
      throttlePct: 0,
      rudderDeg: 0,
      phase: 'DECEL_COAST',
      distanceM: dist,
      remainingDistM: dRem,
      closingSpeedMps: Number(vClose.toFixed(3)),
      coastDistM: Number(dCoast.toFixed(3)),
      headingErrDeg: 0,
      desiredYawDeg: boat.yaw_deg,
      dutyRatio: 0,
      pidTerms: { p: 0, i: 0, d: 0 },
      shouldDisengage: false,
      reason: `도착 반경 내 잔여속도 감쇠 중 (v=${vClose.toFixed(2)}m/s)`,
      nextState: {
        phase: 'DECEL_COAST',
        lostSinceMs: null,
        prevYawDeg: boat.yaw_deg,
        prevYawMs: nowMs,
        integralDegSec: 0,
        wallEscapeUntilMs: null,
        lastRudderDeg: 0,
        prevX: boat.x_m,
        prevY: boat.y_m,
        prevPosMs: nowMs,
        brakeUntilMs: null,
        arrivedSinceMs: null,
        ...nt,
      },
    };
  }

  const desiredRad = Math.atan2(dy, dx);
  const desiredYawDeg = desiredRad * RAD2DEG;
  const headingErrDeg = wrapAngleDeg(desiredYawDeg - boat.yaw_deg);

  const r = Math.hypot(boat.x_m, boat.y_m);
  const yawRad = boat.yaw_deg * DEG2RAD;
  const outwardDot =
    r > 1e-6 ? Math.cos(yawRad) * (boat.x_m / r) + Math.sin(yawRad) * (boat.y_m / r) : 0;

  // Tank wall escape takes priority over collision-guard braking.
  const continuingEscape = prevState.wallEscapeUntilMs !== null && nowMs < prevState.wallEscapeUntilMs;
  const triggerEscape = r >= cfg.wallEscapeRadiusM && outwardDot > 0.35;

  if (cfg.reverseSupported && (continuingEscape || triggerEscape)) {
    const escapeUntil = continuingEscape ? prevState.wallEscapeUntilMs! : nowMs + 950;
    const inwardYawDeg = r > 1e-6 ? Math.atan2(-boat.y_m, -boat.x_m) * RAD2DEG : wrapAngleDeg(boat.yaw_deg + 180);
    const inwardErr = wrapAngleDeg(inwardYawDeg - boat.yaw_deg);
    const reverseRudder = inwardErr === 0 ? cfg.maxRudderDeg : -Math.sign(inwardErr) * cfg.maxRudderDeg;
    const nt = advanceNeutralTracking(prevState, -minRev, nowMs);
    return {
      throttlePct: -minRev,
      rudderDeg: reverseRudder,
      phase: 'WALL_ESCAPE',
      distanceM: dist,
      remainingDistM: dRem,
      closingSpeedMps: Number(vClose.toFixed(3)),
      coastDistM: Number(dCoast.toFixed(3)),
      headingErrDeg,
      desiredYawDeg,
      dutyRatio: 1,
      pidTerms: { p: 0, i: 0, d: 0 },
      shouldDisengage: false,
      reason: `수조 벽(r=${r.toFixed(2)}m) 안전 후진 탈출 중`,
      nextState: {
        phase: 'WALL_ESCAPE',
        lostSinceMs: null,
        prevYawDeg: boat.yaw_deg,
        prevYawMs: nowMs,
        integralDegSec: 0,
        wallEscapeUntilMs: escapeUntil,
        lastRudderDeg: reverseRudder,
        prevX: boat.x_m,
        prevY: boat.y_m,
        prevPosMs: nowMs,
        brakeUntilMs: null,
        ...nt,
      },
    };
  }

  // Active collision-guard reverse brake if coasting distance overshoots safety standoff.
  const continuingBrake =
    cfg.reverseSupported &&
    prevState.brakeUntilMs != null &&
    nowMs < prevState.brakeUntilMs &&
    vClose > 0.04;
  const triggerBrake =
    cfg.reverseSupported &&
    vClose >= cfg.brakeMinSpeedMps &&
    dCoast > dRem + cfg.brakeOvershootM;

  if (continuingBrake || triggerBrake) {
    const lastDir = prevState.lastThrottleDir ?? 0;
    const neutralElapsed =
      lastDir <= 0
        ? cfg.directionChangeDelayMs
        : prevState.neutralSinceMs != null
          ? Math.max(0, nowMs - prevState.neutralSinceMs)
          : 0;

    if (continuingBrake || neutralElapsed >= cfg.directionChangeDelayMs) {
      const durationMs = Math.round(clamp((vClose / Math.max(0.2, cfg.reverseDecelMps2)) * 1000, 180, 320));
      const brakeUntil = prevState.brakeUntilMs ?? nowMs + durationMs;
      const nt = advanceNeutralTracking(prevState, -minRev, nowMs);
      return {
        throttlePct: -minRev,
        rudderDeg: 0,
        phase: 'ACTIVE_BRAKE',
        distanceM: dist,
        remainingDistM: dRem,
        closingSpeedMps: Number(vClose.toFixed(3)),
        coastDistM: Number(dCoast.toFixed(3)),
        headingErrDeg: 0,
        desiredYawDeg: boat.yaw_deg,
        dutyRatio: 1,
        pidTerms: { p: 0, i: 0, d: 0 },
        shouldDisengage: false,
        reason: `충돌 예측(활주 ${dCoast.toFixed(2)}m > 여유 ${Math.max(0, dRem).toFixed(2)}m) — 단발 역추진 제동`,
        nextState: {
          phase: 'ACTIVE_BRAKE',
          lostSinceMs: null,
          prevYawDeg: boat.yaw_deg,
          prevYawMs: nowMs,
          integralDegSec: 0,
          wallEscapeUntilMs: null,
          lastRudderDeg: 0,
          prevX: boat.x_m,
          prevY: boat.y_m,
          prevPosMs: nowMs,
          brakeUntilMs: brakeUntil,
          ...nt,
        },
      };
    }

    const nt = advanceNeutralTracking(prevState, 0, nowMs);
    return {
      throttlePct: 0,
      rudderDeg: 0,
      phase: 'DECEL_COAST',
      distanceM: dist,
      remainingDistM: dRem,
      closingSpeedMps: Number(vClose.toFixed(3)),
      coastDistM: Number(dCoast.toFixed(3)),
      headingErrDeg: 0,
      desiredYawDeg: boat.yaw_deg,
      dutyRatio: 0,
      pidTerms: { p: 0, i: 0, d: 0 },
      shouldDisengage: false,
      reason: `역추진 제동 전 중립 대기 (${Math.round(neutralElapsed)}/${cfg.directionChangeDelayMs}ms)`,
      nextState: {
        phase: 'DECEL_COAST',
        lostSinceMs: null,
        prevYawDeg: boat.yaw_deg,
        prevYawMs: nowMs,
        integralDegSec: 0,
        wallEscapeUntilMs: null,
        lastRudderDeg: 0,
        prevX: boat.x_m,
        prevY: boat.y_m,
        prevPosMs: nowMs,
        brakeUntilMs: null,
        ...nt,
      },
    };
  }

  const yawRateDps = estimateYawRateDps(boat, prevState, nowMs);

  let effectiveHeadingErr = headingErrDeg;
  let wallSteeringActive = false;
  if (r >= cfg.wallWarnRadiusM && outwardDot > 0.25 && r > 1e-6) {
    wallSteeringActive = true;
    const urx = boat.x_m / r;
    const ury = boat.y_m / r;
    const t1x = -ury;
    const t1y = urx;
    const d1 = t1x * Math.cos(desiredRad) + t1y * Math.sin(desiredRad);
    const h1 = t1x * Math.cos(yawRad) + t1y * Math.sin(yawRad);
    const score1 = Math.abs(d1) > 0.05 ? d1 : h1;
    const sign = score1 >= 0 ? 1 : -1;
    const safeX = sign * t1x - 0.65 * urx;
    const safeY = sign * t1y - 0.65 * ury;
    const safeLen = Math.hypot(safeX, safeY) || 1;
    const blend = clamp(
      (r - cfg.wallWarnRadiusM) / Math.max(0.02, cfg.wallEscapeRadiusM - cfg.wallWarnRadiusM),
      0.25,
      1,
    );
    const bx = Math.cos(desiredRad) * (1 - blend) + (safeX / safeLen) * blend;
    const by = Math.sin(desiredRad) * (1 - blend) + (safeY / safeLen) * blend;
    const blendedYawDeg = Math.atan2(by, bx) * RAD2DEG;
    effectiveHeadingErr = wrapAngleDeg(blendedYawDeg - boat.yaw_deg);
  }

  const rawDtSec = prevState.prevYawMs !== null ? (nowMs - prevState.prevYawMs) / 1000 : 0;
  const dtSec = rawDtSec >= 0.01 && rawDtSec <= 0.6 ? rawDtSec : 0;

  let nextIntegral = prevState.integralDegSec;
  if (cfg.ki <= 0 || cfg.maxIntegralDeg <= 0) {
    nextIntegral = 0;
  } else if (Math.abs(effectiveHeadingErr) <= cfg.deadbandDeg) {
    nextIntegral = prevState.integralDegSec * 0.92;
  } else if (Math.abs(effectiveHeadingErr) <= 45) {
    const maxInt = cfg.maxIntegralDeg / cfg.ki;
    nextIntegral = clamp(prevState.integralDegSec + effectiveHeadingErr * dtSec, -maxInt, maxInt);
  }

  const inDeadband = Math.abs(effectiveHeadingErr) <= cfg.deadbandDeg;
  const pTerm = inDeadband ? 0 : cfg.kp * effectiveHeadingErr;
  const iTerm = cfg.ki > 0 ? clamp(cfg.ki * nextIntegral, -cfg.maxIntegralDeg, cfg.maxIntegralDeg) : 0;
  const dTerm = -cfg.kd * yawRateDps;
  const rawRudder = pTerm + iTerm + dTerm;
  const rudderDeg =
    inDeadband && Math.abs(iTerm) < 0.5 && Math.abs(dTerm) < 0.5
      ? 0
      : Math.round(clamp(rawRudder, -cfg.maxRudderDeg, cfg.maxRudderDeg));

  const isAlign = Math.abs(effectiveHeadingErr) > cfg.turnThresholdDeg;
  const coastCutoff = !isAlign && dCoast >= dRem - cfg.coastMarginM;

  let phase: GuidancePhase;
  let dutyRatio: number;
  let throttlePct: number;

  if (coastCutoff) {
    phase = 'DECEL_COAST';
    dutyRatio = 0;
    throttlePct = 0;
  } else if (isAlign) {
    phase = 'ALIGN_TURN';
    dutyRatio = 0.5;
    if (!cfg.pulseMode) {
      throttlePct = minFwd;
    } else {
      const period = Math.max(200, cfg.pulsePeriodMs);
      const phaseInCycle = (((nowMs % period) + period) % period) / period;
      throttlePct = phaseInCycle < dutyRatio ? minFwd : 0;
    }
  } else if (dist >= cfg.slowDistM) {
    phase = 'APPROACH';
    dutyRatio = 1.0;
    throttlePct = cruiseFwd;
  } else {
    phase = 'DECEL_COAST';
    const span = Math.max(0.02, cfg.slowDistM - cfg.stopDistM);
    const frac = clamp((dist - cfg.stopDistM) / span, 0, 1);
    dutyRatio = 0.25 + frac * 0.55;
    if (!cfg.pulseMode) {
      throttlePct = minFwd;
    } else {
      const basePeriod = Math.max(200, cfg.pulsePeriodMs);
      const minOn = Math.min(cfg.minBurstOnMs, basePeriod);
      const period =
        dutyRatio * basePeriod >= minOn
          ? basePeriod
          : Math.round(clamp(minOn / Math.max(0.12, dutyRatio), basePeriod, 1400));
      const onRatio = clamp(minOn > dutyRatio * period ? minOn / period : dutyRatio, 0, 1);
      const phaseInCycle = (((nowMs % period) + period) % period) / period;
      throttlePct = phaseInCycle < onRatio ? minFwd : 0;
    }
  }

  const nt = advanceNeutralTracking(prevState, throttlePct, nowMs);
  const reason = wallSteeringActive
    ? `수조 경계 내측 조향 유도 (r=${r.toFixed(2)}m)`
    : phase === 'ALIGN_TURN'
      ? `선수 정렬 펄스 선회 (오차 ${effectiveHeadingErr.toFixed(0)}°)`
      : coastCutoff
        ? `관성 활주 감속 중 (여유 ${dRem.toFixed(2)}m · 예측활주 ${dCoast.toFixed(2)}m)`
        : phase === 'DECEL_COAST'
          ? `감속 펄스 접근 (여유 ${dRem.toFixed(2)}m · 듀티 ${Math.round(dutyRatio * 100)}%)`
          : `목표 순항 접근 (${dist.toFixed(2)}m · 속도 ${vClose.toFixed(2)}m/s)`;

  return {
    throttlePct,
    rudderDeg: coastCutoff ? Math.round(clamp(rudderDeg, -20, 20)) : rudderDeg,
    phase,
    distanceM: dist,
    remainingDistM: dRem,
    closingSpeedMps: Number(vClose.toFixed(3)),
    coastDistM: Number(dCoast.toFixed(3)),
    headingErrDeg,
    desiredYawDeg,
    dutyRatio,
    pidTerms: {
      p: Number(pTerm.toFixed(1)),
      i: Number(iTerm.toFixed(1)),
      d: Number(dTerm.toFixed(1)),
    },
    shouldDisengage: false,
    reason,
    nextState: {
      phase,
      lostSinceMs: null,
      prevYawDeg: boat.yaw_deg,
      prevYawMs: nowMs,
      integralDegSec: nextIntegral,
      wallEscapeUntilMs: null,
      lastRudderDeg: rudderDeg,
      prevX: boat.x_m,
      prevY: boat.y_m,
      prevPosMs: nowMs,
      brakeUntilMs: null,
      ...nt,
    },
  };
}
