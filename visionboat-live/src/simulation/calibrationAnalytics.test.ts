import test from 'node:test';
import assert from 'node:assert/strict';
import {
  buildDualAxisChartGeometry,
  computeCalibrationAnalyticsSummary,
  extractCalibrationEvents,
} from './calibrationAnalytics';
import { INITIAL_CALIBRATION_STATE } from './kinematics';
import type { ImuHistoryPoint } from '../types/telemetry';

function makePoint(overrides: Partial<ImuHistoryPoint> & { timeSec: number }): ImuHistoryPoint {
  return {
    ax: 0,
    ay: 0,
    az: 9.81,
    gx: 0,
    gy: 0,
    gz: 0,
    mx: 2,
    my: 29,
    mz: -40,
    rollDeg: 0,
    pitchDeg: 0,
    yawDeg: 0,
    posErrMm: 5,
    reprojErrPx: 0.45,
    driftMm: 4,
    isCalibrating: false,
    arucoDetected: true,
    ...overrides,
  };
}

test('computeCalibrationAnalyticsSummary tracks drift slope, peak errors, and correction gain after calibration sweep', () => {
  const history: ImuHistoryPoint[] = [
    // Drift buildup phase
    makePoint({ timeSec: 1.0, posErrMm: 10.0, reprojErrPx: 0.62, driftMm: 9.5 }),
    makePoint({ timeSec: 2.0, posErrMm: 15.0, reprojErrPx: 0.78, driftMm: 14.5 }),
    makePoint({ timeSec: 3.0, posErrMm: 22.0, reprojErrPx: 0.96, driftMm: 21.5 }),
    // 4-corner AprilTag calibration sweep (camera away from boat -> arucoDetected=false)
    makePoint({ timeSec: 3.5, posErrMm: 16.0, reprojErrPx: 0, driftMm: 16.0, isCalibrating: true, arucoDetected: false }),
    makePoint({ timeSec: 4.0, posErrMm: 8.0, reprojErrPx: 0, driftMm: 8.0, isCalibrating: true, arucoDetected: false }),
    // Post-calibration tracking phase (errors sharply reduced, slow drift resumes)
    makePoint({ timeSec: 4.5, posErrMm: 2.2, reprojErrPx: 0.36, driftMm: 1.4 }),
    makePoint({ timeSec: 5.5, posErrMm: 3.1, reprojErrPx: 0.39, driftMm: 2.4 }),
    makePoint({ timeSec: 6.5, posErrMm: 4.1, reprojErrPx: 0.42, driftMm: 3.4 }),
  ];

  const summary = computeCalibrationAnalyticsSummary(history, {
    ...INITIAL_CALIBRATION_STATE,
    calibrationCount: 2,
  });

  assert.equal(summary.sampleCount, 8);
  assert.equal(summary.validDetectionCount, 6);
  assert.equal(summary.peakPosErrMm, 22.0);
  assert.equal(summary.peakReprojPx, 0.96);
  assert.equal(summary.currentPosErrMm, 4.1);
  assert.equal(summary.currentReprojPx, 0.42);
  assert.ok(
    Math.abs(summary.driftRateMmPerSec - 1.0) < 0.05,
    `Expected ~1.0 mm/s trailing drift rate, got ${summary.driftRateMmPerSec}`
  );
  assert.equal(summary.calibrationEvents.length, 1);
  assert.ok(summary.lastCompletedEvent !== null);
  assert.equal(summary.lastCompletedEvent?.beforeErrMm, 22.0);
  assert.equal(summary.lastCompletedEvent?.afterErrMm, 2.2);
  assert.ok(
    (summary.lastCompletedEvent?.reductionPct ?? 0) > 85,
    `Expected >85% position error reduction, got ${summary.lastCompletedEvent?.reductionPct}`
  );
});

test('buildDualAxisChartGeometry segments reprojection error cleanly around calibration gaps and scales axes properly', () => {
  const history: ImuHistoryPoint[] = [
    makePoint({ timeSec: 0.0, posErrMm: 12, reprojErrPx: 0.65, driftMm: 11 }),
    makePoint({ timeSec: 1.0, posErrMm: 24, reprojErrPx: 1.05, driftMm: 23 }),
    makePoint({ timeSec: 1.5, posErrMm: 14, reprojErrPx: 0, driftMm: 14, isCalibrating: true, arucoDetected: false }),
    makePoint({ timeSec: 2.0, posErrMm: 6, reprojErrPx: 0, driftMm: 6, isCalibrating: true, arucoDetected: false }),
    makePoint({ timeSec: 2.5, posErrMm: 2.5, reprojErrPx: 0.38, driftMm: 1.5 }),
    makePoint({ timeSec: 3.5, posErrMm: 3.5, reprojErrPx: 0.41, driftMm: 2.5 }),
  ];

  const geom = buildDualAxisChartGeometry(history, {
    width: 820,
    height: 240,
    padL: 48,
    padR: 48,
    padT: 18,
    padB: 28,
  });

  // Left axis stays >= 30mm so the 25mm auto-recalibration threshold line sits inside plot bounds
  assert.ok(geom.posMaxMm >= 30);
  assert.ok(geom.thresholdY >= geom.plotY && geom.thresholdY <= geom.plotY + geom.plotH);

  // Reprojection path must break into 2 clean segments around the calibration sweep rather than dipping to 0px
  assert.equal(geom.reprojSegments.length, 2);
  assert.ok(geom.posLinePath.startsWith('M '));
  assert.ok(geom.posAreaPath.endsWith(' Z'));
  assert.equal(geom.calibrationBands.length, 1);
  assert.equal(geom.calibrationBands[0].completed, true);
  assert.equal(geom.points[2].reprojY, null);
  assert.ok(geom.points[4].reprojY !== null);
});

test('extractCalibrationEvents handles ongoing calibration sweep gracefully without false after-error', () => {
  const history: ImuHistoryPoint[] = [
    makePoint({ timeSec: 1.0, posErrMm: 20, reprojErrPx: 0.9, driftMm: 19 }),
    makePoint({ timeSec: 1.5, posErrMm: 15, reprojErrPx: 0, driftMm: 15, isCalibrating: true, arucoDetected: false }),
  ];

  const events = extractCalibrationEvents(history);
  assert.equal(events.length, 1);
  assert.equal(events[0].completed, false);
  assert.equal(events[0].beforeErrMm, 20);
  assert.equal(events[0].afterErrMm, null);
  assert.equal(events[0].reductionMm, null);
});
