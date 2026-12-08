import type {
  ArucoDetectionResult,
  ArucoVisibilityStatus,
  BoatActuators,
  BoatPose,
  CalibrationState,
  CameraRigState,
  CornerAprilTag,
  Imu9AxisData,
  MissionEntities,
  ProjectedAprilTag,
  ProjectedPoint2D,
  TankDimensions,
  TrajectoryPreset,
  Vec3,
} from '../types/telemetry';

export const TANK_DIMENSIONS: TankDimensions = {
  diameter: 1.2,
  radius: 0.6,
  totalHeight: 0.3,
  lengthX: 1.2,
  widthY: 1.2,
  depthZ: 0.21,     // 21 cm water depth inside 30 cm tall foldable pool
  freeboardZ: 0.09, // 9 cm dark-navy freeboard above water surface (total 30 cm)
};

export const BOAT_WALL_CLEARANCE_M = 0.14;
export const MAX_NAV_RADIUS_M = TANK_DIMENSIONS.radius - BOAT_WALL_CLEARANCE_M; // 0.46 m

// Single overhead Arduino Pan-Tilt camera outside SW rim with full sightline to all 4 rim AprilTags
export const DEFAULT_CAMERA_RIG: CameraRigState = {
  mountX: -0.78,
  mountY: -0.78,
  mountZ: 0.92,
  neutralPanDeg: 45,
  panDeg: 45,
  tiltDeg: -36,
  hfovDeg: 58,
  autoTrack: true,
};

// 4 Fixed AprilTag 36h11 Ground-Control Anchors mounted on the 4 diagonal quadrants of the circular pool rim
export const APRILTAG_SIZE_M = 0.075;
const RIM_TAG_COORD = 0.431; // radius ~0.61 m on top of the 120 cm diameter pool rim

export const CORNER_APRILTAGS: CornerAprilTag[] = [
  { id: 0, label: 'Tag #0', cornerName: '남서', x: -RIM_TAG_COORD, y: -RIM_TAG_COORD, z: 0.096 },
  { id: 1, label: 'Tag #1', cornerName: '남동', x: RIM_TAG_COORD, y: -RIM_TAG_COORD, z: 0.096 },
  { id: 2, label: 'Tag #2', cornerName: '북동', x: RIM_TAG_COORD, y: RIM_TAG_COORD, z: 0.096 },
  { id: 3, label: 'Tag #3', cornerName: '북서', x: -RIM_TAG_COORD, y: RIM_TAG_COORD, z: 0.096 },
];

export const INITIAL_CALIBRATION_STATE: CalibrationState = {
  mode: 'TRACKING',
  autoRecalibrate: true,
  activeTagIndex: -1,
  tagHoldElapsedSec: 0,
  calibratedTagIds: [0, 1, 2, 3],
  driftPanDeg: 0.08,
  driftTiltDeg: 0.04,
  driftMm: 2.4,
  lastCalibratedAtSec: 0,
  calibrationCount: 1,
};

export const CALIBRATION_AUTO_DRIFT_THRESHOLD_MM = 25;
export const CALIBRATION_TAG_HOLD_SEC = 0.62;

export const DEFAULT_MISSION_ENTITIES: MissionEntities = {
  rescueTarget: { x: 0.27, y: 0.16 },
  goalPoint: { x: -0.28, y: 0.22 },
  targetCaptured: false,
  phase: 'APPROACH_TARGET',
};

export const INITIAL_BOAT_POSE: BoatPose = {
  x: -0.28,
  y: -0.18,
  z: 0,
  rollDeg: 0,
  pitchDeg: 0,
  yawDeg: 32,
  surgeSpeed: 0.14,
  yawRateDeg: 0,
  throttle: 0.48,
  rudderDeg: 0,
};

export const ARUCO_MARKER_ID = 12;
export const ARUCO_MARKER_SIZE_M = 0.068;
export const ARUCO_DECK_HEIGHT_M = 0.064;
export const RESCUE_CAPTURE_DIST_M = 0.15;
export const GOAL_DELIVERY_DIST_M = 0.14;
export const CAMERA_ASPECT = 16 / 9;
export const CAMERA_RES_W = 1280;
export const CAMERA_RES_H = 720;

export const MAX_RUDDER_DEG = 35;
export const MIN_THROTTLE = -0.35;
export const MAX_THROTTLE = 1.0;

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;
const GRAVITY = 9.80665;
const BOAT_MAX_SPEED_MPS = 0.36;
const BOAT_EFFECTIVE_WHEELBASE_M = 0.15; // hydrodynamic turning arm for single rudder in 120 cm pool

// Korea geomagnetic field approx (~50 uT, inclination ~54 deg down, pointing North/+Y)
const GLOBAL_MAG_UT: Vec3 = {
  x: 1.8,
  y: 29.4,
  z: -40.4,
};

export function clamp(value: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, value));
}

export function normalizeAngleDeg(deg: number): number {
  let a = ((deg + 180) % 360 + 360) % 360 - 180;
  if (a === -180) a = 180;
  return a;
}

export function shortestAngleDeltaDeg(fromDeg: number, toDeg: number): number {
  return normalizeAngleDeg(toDeg - fromDeg);
}

/**
 * Converts global pan/tilt angles to Arduino 0..180 servo PWM degrees for any corner rig.
 */
export function toArduinoServoAngles(rig: CameraRigState): {
  panServoDeg: number;
  tiltServoDeg: number;
} {
  // Neutral pan looking toward tank center (rig.neutralPanDeg) maps to servo 90 deg
  const relPan = shortestAngleDeltaDeg(rig.neutralPanDeg, rig.panDeg);
  const panServoDeg = clamp(90 + relPan, 0, 180);
  // Tilt -45 deg maps to servo 90 deg
  const tiltServoDeg = clamp(90 + (rig.tiltDeg + 45), 15, 165);
  return { panServoDeg, tiltServoDeg };
}

/**
 * Converts an Arduino Pan servo PWM command (0..180 deg) back into global tank panDeg
 * relative to the corner rig's neutral center-facing angle.
 */
export function globalPanFromServoDeg(rig: CameraRigState, panServoDeg: number): number {
  const clampedServo = clamp(panServoDeg, 0, 180);
  return normalizeAngleDeg(rig.neutralPanDeg + (clampedServo - 90));
}

/**
 * Clamps a desired global pan angle to the physical +-90 deg sweep of the Arduino pan servo.
 */
export function clampCornerPanDeg(rig: CameraRigState, desiredPanDeg: number): number {
  const rel = clamp(shortestAngleDeltaDeg(rig.neutralPanDeg, desiredPanDeg), -90, 90);
  return normalizeAngleDeg(rig.neutralPanDeg + rel);
}

/**
 * Starts a 4-corner AprilTag sweep to recalibrate the camera's global coordinate frame.
 */
export function startCalibrationSweep(prev: CalibrationState): CalibrationState {
  return {
    ...prev,
    mode: 'CALIBRATING',
    activeTagIndex: 0,
    tagHoldElapsedSec: 0,
    calibratedTagIds: [],
  };
}

/**
 * Steps the single-camera AprilTag global coordinate recalibration state machine:
 * - In TRACKING mode: servo backlash slowly accumulates pan/tilt drift (mm).
 *   When autoRecalibrate is on and drift exceeds threshold, automatically initiates a corner sweep.
 * - In CALIBRATING mode: directs the Arduino pan-tilt rig to scan Corner AprilTags #0 -> #1 -> #2 -> #3,
 *   locks onto each known anchor, solves global extrinsics, resets drift to ~0, and resumes boat tracking.
 */
export function stepCalibrationState(
  prev: CalibrationState,
  cameraRig: CameraRigState,
  dtSec: number,
  simTime: number
): { calibration: CalibrationState; aimTarget: Vec3 | null } {
  if (prev.mode === 'TRACKING') {
    const nextPanDrift = clamp(prev.driftPanDeg + 0.032 * dtSec, -2.5, 2.5);
    const nextTiltDrift = clamp(prev.driftTiltDeg + 0.019 * dtSec, -2.0, 2.0);
    // Projected coordinate drift at ~1.44m average range to 120 cm pool center (in mm)
    const angularDriftRad = Math.hypot(nextPanDrift, nextTiltDrift) * DEG2RAD;
    const driftMm = angularDriftRad * 1440;

    if (prev.autoRecalibrate && driftMm >= CALIBRATION_AUTO_DRIFT_THRESHOLD_MM) {
      const started = startCalibrationSweep({
        ...prev,
        driftPanDeg: nextPanDrift,
        driftTiltDeg: nextTiltDrift,
        driftMm,
      });
      const firstTag = CORNER_APRILTAGS[0];
      return {
        calibration: started,
        aimTarget: { x: firstTag.x, y: firstTag.y, z: firstTag.z },
      };
    }

    return {
      calibration: {
        ...prev,
        driftPanDeg: nextPanDrift,
        driftTiltDeg: nextTiltDrift,
        driftMm,
      },
      aimTarget: null,
    };
  }

  // CALIBRATING mode: aim at current corner AprilTag and verify lock
  const idx = clamp(prev.activeTagIndex, 0, CORNER_APRILTAGS.length - 1);
  const tag = CORNER_APRILTAGS[idx];
  const desired = computeAutoTrackAngles(
    { x: cameraRig.mountX, y: cameraRig.mountY, z: cameraRig.mountZ },
    { x: tag.x, y: tag.y, z: tag.z }
  );

  const panErr = Math.abs(shortestAngleDeltaDeg(cameraRig.panDeg, desired.panDeg));
  const tiltErr = Math.abs(cameraRig.tiltDeg - desired.tiltDeg);
  const isAligned = panErr < 2.8 && tiltErr < 2.8;

  const holdSec = isAligned ? prev.tagHoldElapsedSec + dtSec : prev.tagHoldElapsedSec;

  if (holdSec >= CALIBRATION_TAG_HOLD_SEC) {
    const nextCalibrated = prev.calibratedTagIds.includes(tag.id)
      ? prev.calibratedTagIds
      : [...prev.calibratedTagIds, tag.id];

    // Reduce residual drift progressively with each observed corner anchor
    const remainingRatio = Math.max(0, 1 - nextCalibrated.length / CORNER_APRILTAGS.length);

    if (idx + 1 >= CORNER_APRILTAGS.length) {
      // All 4 corner AprilTags locked -> Global coordinate frame recalibrated!
      return {
        calibration: {
          ...prev,
          mode: 'TRACKING',
          activeTagIndex: -1,
          tagHoldElapsedSec: 0,
          calibratedTagIds: nextCalibrated,
          driftPanDeg: 0,
          driftTiltDeg: 0,
          driftMm: 1.2,
          lastCalibratedAtSec: simTime,
          calibrationCount: prev.calibrationCount + 1,
        },
        aimTarget: null,
      };
    }

    const nextTag = CORNER_APRILTAGS[idx + 1];
    return {
      calibration: {
        ...prev,
        activeTagIndex: idx + 1,
        tagHoldElapsedSec: 0,
        calibratedTagIds: nextCalibrated,
        driftPanDeg: prev.driftPanDeg * remainingRatio,
        driftTiltDeg: prev.driftTiltDeg * remainingRatio,
        driftMm: Math.max(1.2, prev.driftMm * remainingRatio),
      },
      aimTarget: { x: nextTag.x, y: nextTag.y, z: nextTag.z },
    };
  }

  return {
    calibration: {
      ...prev,
      tagHoldElapsedSec: holdSec,
    },
    aimTarget: { x: tag.x, y: tag.y, z: tag.z },
  };
}

/**
 * Maps right-handed Global Engineering Z-Up coordinates (X=East, Y=North, Z=Up)
 * to Three.js right-handed Y-Up coordinates (X=Right, Y=Up, Z=Out-of-screen).
 */
export function globalToThree(p: Vec3): Vec3 {
  return {
    x: p.x,
    y: p.z,
    z: p.y === 0 ? 0 : -p.y,
  };
}

export function dot3(a: Vec3, b: Vec3): number {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

export function sub3(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

export function add3(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function scale3(a: Vec3, s: number): Vec3 {
  return { x: a.x * s, y: a.y * s, z: a.z * s };
}

export function len3(a: Vec3): number {
  return Math.hypot(a.x, a.y, a.z);
}

export function normalize3(a: Vec3): Vec3 {
  const l = len3(a);
  if (l < 1e-9) return { x: 1, y: 0, z: 0 };
  return { x: a.x / l, y: a.y / l, z: a.z / l };
}

export function cross3(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

export interface OrthonormalBasis {
  forward: Vec3; // +X_body in global coords
  left: Vec3;    // +Y_body in global coords
  up: Vec3;      // +Z_body in global coords
}

export function getBoatBasis(rollDeg: number, pitchDeg: number, yawDeg: number): OrthonormalBasis {
  const psi = yawDeg * DEG2RAD;
  const theta = pitchDeg * DEG2RAD;
  const phi = rollDeg * DEG2RAD;

  const cPsi = Math.cos(psi);
  const sPsi = Math.sin(psi);
  const cTh = Math.cos(theta);
  const sTh = Math.sin(theta);
  const cPh = Math.cos(phi);
  const sPh = Math.sin(phi);

  const f0: Vec3 = { x: cPsi, y: sPsi, z: 0 };
  const l0: Vec3 = { x: -sPsi, y: cPsi, z: 0 };
  const u0: Vec3 = { x: 0, y: 0, z: 1 };

  const f1 = add3(scale3(f0, cTh), scale3(u0, sTh));
  const l1 = l0;
  const u1 = add3(scale3(f0, -sTh), scale3(u0, cTh));

  const f2 = f1;
  const l2 = add3(scale3(l1, cPh), scale3(u1, sPh));
  const u2 = add3(scale3(l1, -sPh), scale3(u1, cPh));

  return { forward: f2, left: l2, up: u2 };
}

export function bodyPointToGlobal(pose: BoatPose, localPt: Vec3): Vec3 {
  const basis = getBoatBasis(pose.rollDeg, pose.pitchDeg, pose.yawDeg);
  return {
    x: pose.x + basis.forward.x * localPt.x + basis.left.x * localPt.y + basis.up.x * localPt.z,
    y: pose.y + basis.forward.y * localPt.x + basis.left.y * localPt.y + basis.up.y * localPt.z,
    z: pose.z + basis.forward.z * localPt.x + basis.left.z * localPt.y + basis.up.z * localPt.z,
  };
}

/**
 * Evaluates deterministic surface wave height and slopes at (x, y, t).
 */
export function evaluateWaterSurface(x: number, y: number, timeSec: number, waveAmp: number) {
  if (waveAmp <= 0.00005) {
    return { height: 0, dHdX: 0, dHdY: 0 };
  }
  const k1x = 5.6;
  const k1y = 2.8;
  const w1 = 2.6;
  const p1 = k1x * x + k1y * y - w1 * timeSec;

  const k2x = -3.6;
  const k2y = 6.4;
  const w2 = 3.4;
  const p2 = k2x * x + k2y * y - w2 * timeSec;

  const a1 = waveAmp * 0.65;
  const a2 = waveAmp * 0.35;

  const height = a1 * Math.sin(p1) + a2 * Math.cos(p2);
  const dHdX = a1 * k1x * Math.cos(p1) - a2 * k2x * Math.sin(p2);
  const dHdY = a1 * k1y * Math.cos(p1) - a2 * k2y * Math.sin(p2);

  return { height, dHdX, dHdY };
}

/**
 * Computes steering rudder angle and single-motor throttle to steer toward a 2D waypoint
 * using nonholonomic marine guidance (cannot spin in place!).
 */
export function computeGuidanceActuators(
  pose: BoatPose,
  waypoint: { x: number; y: number },
  cruiseThrottle = 0.62
): BoatActuators {
  const dx = waypoint.x - pose.x;
  const dy = waypoint.y - pose.y;
  const dist = Math.hypot(dx, dy);

  const desiredYawDeg = Math.atan2(dy, dx) * RAD2DEG;
  let headingErrDeg = shortestAngleDeltaDeg(pose.yawDeg, desiredYawDeg);

  // Near tank perimeter during a sharp U-turn (>115 deg), turn toward the open tank interior
  if (Math.abs(headingErrDeg) > 115) {
    const centerYawDeg = Math.atan2(-pose.y, -pose.x) * RAD2DEG;
    const towardCenterErr = shortestAngleDeltaDeg(pose.yawDeg, centerYawDeg);
    if (Math.abs(towardCenterErr) > 10) {
      headingErrDeg = towardCenterErr > 0 ? 135 : -135;
    }
  }

  // Rudder proportional control (clamped to physical servo bounds +-35 deg)
  const rudderDeg = clamp(headingErrDeg * 0.9, -MAX_RUDDER_DEG, MAX_RUDDER_DEG);

  // Keep steady forward prop wash so the single rudder has hydrodynamic steering authority
  const turnFactor = clamp(1 - Math.abs(headingErrDeg) / 165, 0.45, 1.0);
  const distFactor = clamp(dist / 0.22, 0.45, 1.0);
  const throttle = clamp(cruiseThrottle * turnFactor * distFactor, 0.30, MAX_THROTTLE);

  return { throttle, rudderDeg };
}

/**
 * Computes autonomous actuator commands and updates rescue mission state machine
 * for the selected operating mode.
 */
export function computeModeActuatorsAndMission(
  preset: TrajectoryPreset,
  pose: BoatPose,
  mission: MissionEntities,
  manualActuators: BoatActuators,
  timeSec: number
): { actuators: BoatActuators; mission: MissionEntities } {
  if (preset === 'manual') {
    return {
      actuators: {
        throttle: clamp(manualActuators.throttle, MIN_THROTTLE, MAX_THROTTLE),
        rudderDeg: clamp(manualActuators.rudderDeg, -MAX_RUDDER_DEG, MAX_RUDDER_DEG),
      },
      mission,
    };
  }

  if (preset === 'rescue') {
    const nextMission: MissionEntities = { ...mission };

    if (nextMission.phase === 'APPROACH_TARGET') {
      const distTarget = Math.hypot(
        nextMission.rescueTarget.x - pose.x,
        nextMission.rescueTarget.y - pose.y
      );
      if (distTarget <= RESCUE_CAPTURE_DIST_M) {
        nextMission.targetCaptured = true;
        nextMission.phase = 'DELIVER_TO_GOAL';
      } else {
        return {
          actuators: computeGuidanceActuators(pose, nextMission.rescueTarget, 0.68),
          mission: nextMission,
        };
      }
    }

    if (nextMission.phase === 'DELIVER_TO_GOAL') {
      const distGoal = Math.hypot(
        nextMission.goalPoint.x - pose.x,
        nextMission.goalPoint.y - pose.y
      );
      if (distGoal <= GOAL_DELIVERY_DIST_M) {
        nextMission.phase = 'MISSION_COMPLETE';
        return {
          actuators: { throttle: 0, rudderDeg: 0 },
          mission: nextMission,
        };
      }
      return {
        actuators: computeGuidanceActuators(pose, nextMission.goalPoint, 0.64),
        mission: nextMission,
      };
    }

    // MISSION_COMPLETE: cut motor throttle and coast to rest (no spinning in place!)
    return {
      actuators: { throttle: 0, rudderDeg: 0 },
      mission: nextMission,
    };
  }

  // Dynamic moving lookahead carrot for Figure-8 or Circle patrol inside the 120 cm round pool
  if (preset === 'figure8') {
    const omega = 0.45;
    const lookAhead = 0.85;
    const carrot = {
      x: 0.34 * Math.sin(omega * (timeSec + lookAhead)),
      y: 0.21 * Math.sin(2 * omega * (timeSec + lookAhead)),
    };
    return {
      actuators: computeGuidanceActuators(pose, carrot, 0.66),
      mission,
    };
  }

  // 'circle'
  const omega = 0.62;
  const lookAhead = 0.72;
  const carrot = {
    x: 0.31 * Math.cos(omega * (timeSec + lookAhead)),
    y: 0.31 * Math.sin(omega * (timeSec + lookAhead)),
  };
  return {
    actuators: computeGuidanceActuators(pose, carrot, 0.62),
    mission,
  };
}

/**
 * Steps nonholonomic single-motor + single-rudder boat dynamics forward by dtSec.
 * CRITICAL PHYSICAL INVARIANT:
 * - Zero speed & zero throttle => ZERO yaw rate (no in-place rotation!).
 * - Turning occurs only from hydrodynamic water flow over the single stern rudder
 *   (proportional to surgeSpeed and rudder deflection angle).
 */
export function stepBoatDynamics(
  prevPose: BoatPose,
  actuators: BoatActuators,
  dtSec: number,
  timeSec: number,
  waveAmp: number
): BoatPose {
  const dt = clamp(dtSec, 0.005, 0.12);
  const throttle = clamp(actuators.throttle, MIN_THROTTLE, MAX_THROTTLE);
  const rudderDeg = clamp(actuators.rudderDeg, -MAX_RUDDER_DEG, MAX_RUDDER_DEG);

  // Longitudinal propulsion & quadratic-like hydrodynamic drag
  const targetSpeed = throttle * BOAT_MAX_SPEED_MPS;
  const responseRate = Math.abs(throttle) > 0.02 ? 2.4 : 1.75; // coasts down smoothly when motor off
  let surgeSpeed =
    prevPose.surgeSpeed + (targetSpeed - prevPose.surgeSpeed) * (1 - Math.exp(-responseRate * dt));
  if (Math.abs(surgeSpeed) < 0.003 && Math.abs(throttle) < 0.01) {
    surgeSpeed = 0;
  }

  // Nonholonomic single-rudder yaw rate:
  // Strictly requires water flow over the rudder (surgeSpeed) — NO spinning in place!
  const rudderRad = rudderDeg * DEG2RAD;
  const yawRateRad =
    Math.abs(surgeSpeed) > 0.005
      ? (surgeSpeed / BOAT_EFFECTIVE_WHEELBASE_M) * Math.tan(rudderRad)
      : 0;
  const yawRateDeg = yawRateRad * RAD2DEG;

  const nextYawDeg = normalizeAngleDeg(prevPose.yawDeg + yawRateDeg * dt);
  const midYawRad = ((prevPose.yawDeg + yawRateDeg * dt * 0.5) * DEG2RAD);

  let nextX = prevPose.x + surgeSpeed * Math.cos(midYawRad) * dt;
  let nextY = prevPose.y + surgeSpeed * Math.sin(midYawRad) * dt;

  // Soft circular pool wall bumper boundary (120 cm diameter => 0.60 m radius)
  const radialDist = Math.hypot(nextX, nextY);
  if (radialDist > MAX_NAV_RADIUS_M) {
    const scale = MAX_NAV_RADIUS_M / radialDist;
    nextX *= scale;
    nextY *= scale;
    surgeSpeed *= 0.35;
  }

  // Wave heave + hydrodynamic roll/pitch attitude
  const wave = evaluateWaterSurface(nextX, nextY, timeSec, waveAmp);
  const psi = nextYawDeg * DEG2RAD;
  const fwdX = Math.cos(psi);
  const fwdY = Math.sin(psi);
  const leftX = -Math.sin(psi);
  const leftY = Math.cos(psi);

  const slopeFwd = wave.dHdX * fwdX + wave.dHdY * fwdY;
  const slopeLeft = wave.dHdX * leftX + wave.dHdY * leftY;

  const wavePitchDeg = Math.atan(slopeFwd) * RAD2DEG * 1.15;
  const waveRollDeg = Math.atan(slopeLeft) * RAD2DEG * 1.35;
  const bankRollDeg = clamp(-yawRateDeg * 0.14, -9, 9);
  const trimPitchDeg = clamp(surgeSpeed * 2.8, -2, 4.5);

  return {
    x: nextX,
    y: nextY,
    z: wave.height,
    rollDeg: clamp(bankRollDeg + waveRollDeg, -28, 28),
    pitchDeg: clamp(trimPitchDeg + wavePitchDeg, -24, 24),
    yawDeg: nextYawDeg,
    surgeSpeed,
    yawRateDeg,
    throttle,
    rudderDeg,
  };
}

/**
 * Computes realistic 9-axis IMU readings (Accelerometer, Gyroscope, Magnetometer)
 * in the boat's body frame (+X forward, +Y port/left, +Z up).
 */
export function computeImu9Axis(
  pose: BoatPose,
  prevPose: BoatPose | null,
  dtSec: number,
  timeSec: number,
  includeNoise = true
): Imu9AxisData {
  const basis = getBoatBasis(pose.rollDeg, pose.pitchDeg, pose.yawDeg);
  const safeDt = Math.max(dtSec, 0.016);

  let linAccelGlobal: Vec3 = { x: 0, y: 0, z: 0 };
  let dRoll = 0;
  let dPitch = 0;
  const dYaw = pose.yawRateDeg;

  if (prevPose) {
    dRoll = (pose.rollDeg - prevPose.rollDeg) / safeDt;
    dPitch = (pose.pitchDeg - prevPose.pitchDeg) / safeDt;
    const dv = (pose.surgeSpeed - prevPose.surgeSpeed) / safeDt;
    const centripetal = pose.surgeSpeed * (dYaw * DEG2RAD);
    linAccelGlobal = add3(
      scale3(basis.forward, clamp(dv, -3.5, 3.5)),
      scale3(basis.left, clamp(centripetal, -3.5, 3.5))
    );
  }

  const specificForceGlobal: Vec3 = {
    x: linAccelGlobal.x,
    y: linAccelGlobal.y,
    z: linAccelGlobal.z + GRAVITY,
  };

  const n1 = includeNoise ? Math.sin(timeSec * 37.3) * 0.032 + Math.cos(timeSec * 61.7) * 0.018 : 0;
  const n2 = includeNoise ? Math.cos(timeSec * 41.1) * 0.032 + Math.sin(timeSec * 53.9) * 0.018 : 0;
  const n3 = includeNoise ? Math.sin(timeSec * 29.7) * 0.036 + Math.cos(timeSec * 71.3) * 0.018 : 0;

  const accel: Vec3 = {
    x: dot3(specificForceGlobal, basis.forward) + n1,
    y: dot3(specificForceGlobal, basis.left) + n2,
    z: dot3(specificForceGlobal, basis.up) + n3,
  };

  const gyro: Vec3 = {
    x: clamp(dRoll, -120, 120) + n1 * 2.1,
    y: clamp(dPitch, -120, 120) + n2 * 2.1,
    z: clamp(dYaw, -180, 180) + n3 * 2.3,
  };

  const mag: Vec3 = {
    x: dot3(GLOBAL_MAG_UT, basis.forward) + n2 * 4.2,
    y: dot3(GLOBAL_MAG_UT, basis.left) + n3 * 4.2,
    z: dot3(GLOBAL_MAG_UT, basis.up) + n1 * 4.2,
  };

  return {
    accel,
    gyro,
    mag,
    rollDeg: pose.rollDeg,
    pitchDeg: pose.pitchDeg,
    yawDeg: pose.yawDeg,
    tempC: 31.4 + Math.sin(timeSec * 0.08) * 0.25,
  };
}

export interface CameraBasis {
  position: Vec3;
  forward: Vec3;
  right: Vec3;
  up: Vec3;
  tanHalfH: number;
  tanHalfV: number;
}

export function getCameraBasis(rig: CameraRigState): CameraBasis {
  const pan = rig.panDeg * DEG2RAD;
  const tilt = rig.tiltDeg * DEG2RAD;

  const cT = Math.cos(tilt);
  const sT = Math.sin(tilt);
  const cP = Math.cos(pan);
  const sP = Math.sin(pan);

  const forward: Vec3 = {
    x: cT * cP,
    y: cT * sP,
    z: sT,
  };

  const right: Vec3 = {
    x: sP,
    y: -cP,
    z: 0,
  };

  const up = normalize3(cross3(right, forward));

  const tanHalfH = Math.tan((rig.hfovDeg * DEG2RAD) / 2);
  const tanHalfV = tanHalfH / CAMERA_ASPECT;

  return {
    position: { x: rig.mountX, y: rig.mountY, z: rig.mountZ },
    forward,
    right,
    up,
    tanHalfH,
    tanHalfV,
  };
}

export function computeAutoTrackAngles(
  camPos: Vec3,
  targetPos: Vec3
): { panDeg: number; tiltDeg: number } {
  const rel = sub3(targetPos, camPos);
  const horizDist = Math.hypot(rel.x, rel.y);
  const panDeg = normalizeAngleDeg(Math.atan2(rel.y, rel.x) * RAD2DEG);
  const tiltDeg = clamp(Math.atan2(rel.z, Math.max(horizDist, 1e-4)) * RAD2DEG, -75, -10);
  return { panDeg, tiltDeg };
}

export function projectGlobalToCamera(point: Vec3, cam: CameraBasis): ProjectedPoint2D {
  const rel = sub3(point, cam.position);
  const depth = dot3(rel, cam.forward);
  if (depth <= 0.08) {
    return { u: -1, v: -1, depth, inFront: false };
  }
  const rx = dot3(rel, cam.right);
  const ry = dot3(rel, cam.up);

  const u = 0.5 + (rx / (depth * cam.tanHalfH)) * 0.5;
  const v = 0.5 - (ry / (depth * cam.tanHalfV)) * 0.5;

  return { u, v, depth, inFront: true };
}

export function computeCameraWaterFootprint(rig: CameraRigState): Array<{ x: number; y: number }> {
  const cam = getCameraBasis(rig);
  const corners = [
    { sx: -1, sy: 1 },
    { sx: 1, sy: 1 },
    { sx: 1, sy: -1 },
    { sx: -1, sy: -1 },
  ];

  const points: Array<{ x: number; y: number }> = [];
  for (const c of corners) {
    const ray = normalize3(
      add3(
        add3(cam.forward, scale3(cam.right, c.sx * cam.tanHalfH)),
        scale3(cam.up, c.sy * cam.tanHalfV)
      )
    );
    const t = ray.z < -0.05 ? Math.min(-cam.position.z / ray.z, 3.2) : 3.2;
    points.push({
      x: cam.position.x + ray.x * t,
      y: cam.position.y + ray.y * t,
    });
  }
  return points;
}

export function computeArucoProjection(
  pose: BoatPose,
  rig: CameraRigState,
  mission: MissionEntities,
  timeSec = 0,
  calibration: CalibrationState = INITIAL_CALIBRATION_STATE,
  markerId = ARUCO_MARKER_ID
): ArucoDetectionResult {
  const cam = getCameraBasis(rig);
  const half = ARUCO_MARKER_SIZE_M / 2;

  const markerCenterGlobal = bodyPointToGlobal(pose, {
    x: 0.0,
    y: 0,
    z: ARUCO_DECK_HEIGHT_M,
  });

  const localCorners: Vec3[] = [
    { x: half, y: half, z: ARUCO_DECK_HEIGHT_M },
    { x: half, y: -half, z: ARUCO_DECK_HEIGHT_M },
    { x: -half, y: -half, z: ARUCO_DECK_HEIGHT_M },
    { x: -half, y: half, z: ARUCO_DECK_HEIGHT_M },
  ];

  const cornersUV = localCorners.map((pt) =>
    projectGlobalToCamera(bodyPointToGlobal(pose, pt), cam)
  );
  const centerUV = projectGlobalToCamera(markerCenterGlobal, cam);

  const axisLen = 0.085;
  const axesUV = {
    origin: centerUV,
    xEnd: projectGlobalToCamera(
      bodyPointToGlobal(pose, { x: axisLen, y: 0, z: ARUCO_DECK_HEIGHT_M }),
      cam
    ),
    yEnd: projectGlobalToCamera(
      bodyPointToGlobal(pose, { x: 0, y: axisLen, z: ARUCO_DECK_HEIGHT_M }),
      cam
    ),
    zEnd: projectGlobalToCamera(
      bodyPointToGlobal(pose, { x: 0, y: 0, z: ARUCO_DECK_HEIGHT_M + axisLen }),
      cam
    ),
  };

  // Single-hull rescue boat perimeter projected to camera view (scaled for 120 cm pool)
  const localHull: Vec3[] = [
    { x: 0.135, y: 0.0, z: 0.025 },
    { x: 0.065, y: -0.055, z: 0.025 },
    { x: -0.115, y: -0.055, z: 0.025 },
    { x: -0.115, y: 0.055, z: 0.025 },
    { x: 0.065, y: 0.055, z: 0.025 },
  ];
  const boatOutlineUV = localHull.map((pt) =>
    projectGlobalToCamera(bodyPointToGlobal(pose, pt), cam)
  );

  // Project Rescue Target (or bow tow position if captured) & Goal Point into Camera View
  const activeTargetGlobal = mission.targetCaptured
    ? bodyPointToGlobal(pose, { x: 0.165, y: 0, z: 0.015 })
    : { x: mission.rescueTarget.x, y: mission.rescueTarget.y, z: 0.02 };

  const rescueTargetUV = projectGlobalToCamera(activeTargetGlobal, cam);
  const goalPointUV = projectGlobalToCamera(
    { x: mission.goalPoint.x, y: mission.goalPoint.y, z: 0.01 },
    cam
  );

  // Project all 4 Fixed Corner AprilTags into Camera View
  const tagHalf = APRILTAG_SIZE_M / 2;
  const aprilTagsUV: ProjectedAprilTag[] = CORNER_APRILTAGS.map((tag, idx) => {
    const cUV = projectGlobalToCamera({ x: tag.x, y: tag.y, z: tag.z }, cam);
    const tCorners = [
      { x: tag.x - tagHalf, y: tag.y + tagHalf, z: tag.z },
      { x: tag.x + tagHalf, y: tag.y + tagHalf, z: tag.z },
      { x: tag.x + tagHalf, y: tag.y - tagHalf, z: tag.z },
      { x: tag.x - tagHalf, y: tag.y - tagHalf, z: tag.z },
    ].map((pt) => projectGlobalToCamera(pt, cam));

    const inView =
      cUV.inFront &&
      cUV.u >= -0.02 &&
      cUV.u <= 1.02 &&
      cUV.v >= -0.02 &&
      cUV.v <= 1.02;

    return {
      id: tag.id,
      label: tag.label,
      cornerName: tag.cornerName,
      centerUV: cUV,
      cornersUV: tCorners,
      inView,
      scanning: calibration.mode === 'CALIBRATING' && calibration.activeTagIndex === idx,
      calibrated: calibration.calibratedTagIds.includes(tag.id),
    };
  });

  const basis = getBoatBasis(pose.rollDeg, pose.pitchDeg, pose.yawDeg);
  const toCamera = normalize3(sub3(cam.position, markerCenterGlobal));
  const facingCos = dot3(basis.up, toCamera);

  const isInside = (p: ProjectedPoint2D) =>
    p.inFront && p.u >= 0.02 && p.u <= 0.98 && p.v >= 0.02 && p.v <= 0.98;

  const insideCount = cornersUV.filter(isInside).length;
  const distanceM = len3(sub3(markerCenterGlobal, cam.position));

  let visibilityStatus: ArucoVisibilityStatus = 'OUT_OF_VIEW';
  if (facingCos > 0.12 && insideCount === 4) {
    visibilityStatus = 'LOCKED';
  } else if (facingCos > 0.08 && (insideCount > 0 || isInside(centerUV))) {
    visibilityStatus = 'PARTIAL';
  }

  const detected = visibilityStatus === 'LOCKED';

  const angleFactor = 1 / Math.max(facingCos, 0.25);
  const driftBiasM = calibration.driftMm / 1000;
  // Realistic close-range (~1.4m) ArUco optical measurement noise (~1.8-3.5 mm RMS) + systematic PTZ drift bias
  const baseErrM = 0.0012 * distanceM * Math.min(angleFactor, 1.8);
  const errX = Math.sin(timeSec * 3.7) * baseErrM + driftBiasM * 0.72;
  const errY = Math.cos(timeSec * 4.3) * baseErrM + driftBiasM * 0.68;
  const errZ = Math.sin(timeSec * 2.9) * baseErrM * 0.9;

  const isTrackingDetection = detected && calibration.mode !== 'CALIBRATING';

  const estimatedGlobalPos: Vec3 = isTrackingDetection
    ? {
        x: pose.x + errX,
        y: pose.y + errY,
        z: pose.z + errZ,
      }
    : { x: pose.x, y: pose.y, z: pose.z };

  const positionErrorMm = isTrackingDetection
    ? Math.hypot(errX, errY, errZ) * 1000
    : calibration.driftMm;
  const reprojectionErrorPx = isTrackingDetection
    ? clamp(
        0.16 + 0.085 * distanceM + calibration.driftMm * 0.032 + 0.03 * Math.abs(Math.sin(timeSec * 5.1)),
        0.15,
        2.4
      )
    : 0;

  return {
    detected,
    visibilityStatus,
    markerId,
    centerUV,
    pixelX: centerUV.inFront ? centerUV.u * CAMERA_RES_W : -1,
    pixelY: centerUV.inFront ? centerUV.v * CAMERA_RES_H : -1,
    cornersUV,
    axesUV,
    boatOutlineUV,
    rescueTargetUV,
    goalPointUV,
    aprilTagsUV,
    distanceM,
    reprojectionErrorPx,
    estimatedGlobalPos,
    positionErrorMm,
  };
}
