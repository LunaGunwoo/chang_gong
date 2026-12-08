import test from 'node:test';
import assert from 'node:assert/strict';
import {
  ARUCO_DECK_HEIGHT_M,
  CORNER_APRILTAGS,
  DEFAULT_CAMERA_RIG,
  DEFAULT_MISSION_ENTITIES,
  INITIAL_BOAT_POSE,
  INITIAL_CALIBRATION_STATE,
  MAX_NAV_RADIUS_M,
  TANK_DIMENSIONS,
  bodyPointToGlobal,
  clampCornerPanDeg,
  computeArucoProjection,
  computeAutoTrackAngles,
  computeCameraWaterFootprint,
  computeImu9Axis,
  computeModeActuatorsAndMission,
  getBoatBasis,
  globalPanFromServoDeg,
  globalToThree,
  normalizeAngleDeg,
  shortestAngleDeltaDeg,
  startCalibrationSweep,
  stepBoatDynamics,
  stepCalibrationState,
  toArduinoServoAngles,
} from './kinematics';
import type { BoatPose, CalibrationState, CameraRigState, MissionEntities } from '../types/telemetry';

test('globalToThree preserves right-handed engineering Z-up to Three.js Y-up mapping', () => {
  assert.deepEqual(globalToThree({ x: 1, y: 0, z: 0 }), { x: 1, y: 0, z: 0 });
  assert.deepEqual(globalToThree({ x: 0, y: 1, z: 0 }), { x: 0, y: 0, z: -1 });
  assert.deepEqual(globalToThree({ x: 0, y: 0, z: 1 }), { x: 0, y: 1, z: 0 });
});

test('nonholonomic physics: boat with zero speed & zero throttle CANNOT spin in place when rudder turns', () => {
  const stationary: BoatPose = {
    x: 0,
    y: 0,
    z: 0,
    rollDeg: 0,
    pitchDeg: 0,
    yawDeg: 45,
    surgeSpeed: 0,
    yawRateDeg: 0,
    throttle: 0,
    rudderDeg: 0,
  };

  let p = stationary;
  for (let i = 0; i < 20; i++) {
    p = stepBoatDynamics(p, { throttle: 0, rudderDeg: 35 }, 0.05, i * 0.05, 0);
  }
  assert.equal(p.surgeSpeed, 0);
  assert.equal(p.yawRateDeg, 0);
  assert.equal(p.yawDeg, 45);
});

test('nonholonomic physics: boat turns smoothly when forward throttle and rudder deflection are applied', () => {
  const start: BoatPose = {
    x: 0,
    y: 0,
    z: 0,
    rollDeg: 0,
    pitchDeg: 0,
    yawDeg: 0,
    surgeSpeed: 0.15,
    yawRateDeg: 0,
    throttle: 0.6,
    rudderDeg: 25,
  };
  const next = stepBoatDynamics(start, { throttle: 0.65, rudderDeg: 25 }, 0.08, 0.08, 0);
  assert.ok(next.surgeSpeed > 0.15);
  assert.ok(next.yawRateDeg > 10, `expected positive yawRateDeg, got ${next.yawRateDeg}`);
  assert.ok(next.yawDeg > start.yawDeg);
});

test('120cm diameter x 30cm height circular pool dimensions and radial boundary clamping hold', () => {
  assert.equal(TANK_DIMENSIONS.diameter, 1.2);
  assert.equal(TANK_DIMENSIONS.radius, 0.6);
  assert.equal(TANK_DIMENSIONS.totalHeight, 0.3);
  assert.ok(Math.abs(TANK_DIMENSIONS.depthZ + TANK_DIMENSIONS.freeboardZ - 0.3) < 1e-9);

  // Push boat straight outward toward rim at 45 deg and confirm circular clamp holds
  let p: BoatPose = {
    ...INITIAL_BOAT_POSE,
    x: 0.42,
    y: 0.42,
    yawDeg: 45,
    surgeSpeed: 0.35,
  };
  for (let i = 0; i < 15; i++) {
    p = stepBoatDynamics(p, { throttle: 1.0, rudderDeg: 0 }, 0.08, i * 0.08, 0);
    assert.ok(
      Math.hypot(p.x, p.y) <= MAX_NAV_RADIUS_M + 1e-6,
      `boat exceeded circular pool wall: r=${Math.hypot(p.x, p.y)}`
    );
  }
});

test('autonomous rescue mission steers to rescue target, captures it, and delivers to goal point', () => {
  let pose: BoatPose = { ...INITIAL_BOAT_POSE };
  let mission: MissionEntities = { ...DEFAULT_MISSION_ENTITIES };
  const dt = 0.08;

  for (let step = 0; step < 320; step++) {
    const t = step * dt;
    const out = computeModeActuatorsAndMission(
      'rescue',
      pose,
      mission,
      { throttle: 0, rudderDeg: 0 },
      t
    );
    mission = out.mission;
    pose = stepBoatDynamics(pose, out.actuators, dt, t, 0.008);
    assert.ok(Math.hypot(pose.x, pose.y) <= MAX_NAV_RADIUS_M + 1e-6);
    if (mission.phase === 'MISSION_COMPLETE') break;
  }

  assert.equal(mission.targetCaptured, true, 'rescue target should be captured');
  assert.equal(mission.phase, 'MISSION_COMPLETE', 'boat should deliver target to goal');
});

test('single Arduino pan-tilt camera can aim at all 4 corner AprilTags and complete global recalibration sweep', () => {
  assert.equal(CORNER_APRILTAGS.length, 4);
  const quadrants = new Set(CORNER_APRILTAGS.map((t) => `${Math.sign(t.x)},${Math.sign(t.y)}`));
  assert.equal(quadrants.size, 4, 'all 4 AprilTags must sit at distinct tank corners');

  // Verify single camera can reach every corner AprilTag within valid Arduino servo limits
  for (const tag of CORNER_APRILTAGS) {
    const angles = computeAutoTrackAngles(
      { x: DEFAULT_CAMERA_RIG.mountX, y: DEFAULT_CAMERA_RIG.mountY, z: DEFAULT_CAMERA_RIG.mountZ },
      { x: tag.x, y: tag.y, z: tag.z }
    );
    const rigAtTag: CameraRigState = {
      ...DEFAULT_CAMERA_RIG,
      panDeg: clampCornerPanDeg(DEFAULT_CAMERA_RIG, angles.panDeg),
      tiltDeg: angles.tiltDeg,
    };
    const servo = toArduinoServoAngles(rigAtTag);
    assert.ok(servo.panServoDeg >= 10 && servo.panServoDeg <= 170, `${tag.label} pan servo out of bounds: ${servo.panServoDeg}`);
    assert.ok(servo.tiltServoDeg >= 15 && servo.tiltServoDeg <= 165, `${tag.label} tilt servo out of bounds: ${servo.tiltServoDeg}`);

    const roundTripPan = globalPanFromServoDeg(DEFAULT_CAMERA_RIG, servo.panServoDeg);
    assert.ok(Math.abs(shortestAngleDeltaDeg(rigAtTag.panDeg, roundTripPan)) < 1e-6);

    const proj = computeArucoProjection(INITIAL_BOAT_POSE, rigAtTag, DEFAULT_MISSION_ENTITIES, 0);
    const matched = proj.aprilTagsUV.find((a) => a.id === tag.id);
    assert.ok(matched && matched.inView, `${tag.label} should be centered in camera view`);
    assert.ok(Math.abs(matched.centerUV.u - 0.5) < 0.02);
    assert.ok(Math.abs(matched.centerUV.v - 0.5) < 0.02);
  }

  // Run full 4-corner recalibration sweep starting with accumulated drift
  let cal: CalibrationState = startCalibrationSweep({
    ...INITIAL_CALIBRATION_STATE,
    driftPanDeg: 0.6,
    driftTiltDeg: 0.4,
    driftMm: 35,
  });
  let rig: CameraRigState = { ...DEFAULT_CAMERA_RIG };
  const dt = 0.08;

  for (let i = 0; i < 120; i++) {
    const t = i * dt;
    const stepOut = stepCalibrationState(cal, rig, dt, t);
    cal = stepOut.calibration;
    if (stepOut.aimTarget) {
      const desired = computeAutoTrackAngles(
        { x: rig.mountX, y: rig.mountY, z: rig.mountZ },
        stepOut.aimTarget
      );
      const alpha = 1 - Math.exp(-9.0 * dt);
      rig = {
        ...rig,
        panDeg: clampCornerPanDeg(
          rig,
          normalizeAngleDeg(rig.panDeg + shortestAngleDeltaDeg(rig.panDeg, desired.panDeg) * alpha)
        ),
        tiltDeg: rig.tiltDeg + (desired.tiltDeg - rig.tiltDeg) * alpha,
      };
    }
    if (cal.mode === 'TRACKING') break;
  }

  assert.equal(cal.mode, 'TRACKING', 'camera should return to tracking after scanning all 4 AprilTags');
  assert.equal(cal.calibratedTagIds.length, 4, 'all 4 corner AprilTags should be sampled');
  assert.ok(cal.driftMm < 2.0, `drift should reset near zero, got ${cal.driftMm}`);
  assert.equal(cal.calibrationCount, INITIAL_CALIBRATION_STATE.calibrationCount + 1);
});

test('9-axis IMU reads +1g on Z when level/stationary and preserves geomagnetic norm when tilted', () => {
  const levelPose: BoatPose = {
    ...INITIAL_BOAT_POSE,
    rollDeg: 0,
    pitchDeg: 0,
    yawDeg: 0,
    surgeSpeed: 0,
    yawRateDeg: 0,
  };
  const imuLevel = computeImu9Axis(levelPose, null, 0.05, 0, false);
  assert.ok(Math.abs(imuLevel.accel.z - 9.80665) < 1e-4);

  const tiltedPose: BoatPose = { ...levelPose, rollDeg: 18, pitchDeg: 14, yawDeg: 110 };
  const imuTilted = computeImu9Axis(tiltedPose, null, 0.05, 0, false);
  const b1 = Math.hypot(imuLevel.mag.x, imuLevel.mag.y, imuLevel.mag.z);
  const b2 = Math.hypot(imuTilted.mag.x, imuTilted.mag.y, imuTilted.mag.z);
  assert.ok(Math.abs(b1 - b2) < 1e-6);
});

test('getBoatBasis and camera water footprint stay valid', () => {
  const b = getBoatBasis(12, -8, 63);
  assert.ok(Math.abs(b.forward.x * b.left.x + b.forward.y * b.left.y + b.forward.z * b.left.z) < 1e-9);
  const footprint = computeCameraWaterFootprint(DEFAULT_CAMERA_RIG);
  assert.equal(footprint.length, 4);
});
