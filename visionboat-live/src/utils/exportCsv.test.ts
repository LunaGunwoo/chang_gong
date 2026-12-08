import test from 'node:test';
import assert from 'node:assert/strict';
import {
  TELEMETRY_CSV_HEADERS,
  buildTelemetryCsv,
  formatTelemetryCsvFilename,
} from './exportCsv';
import type { ImuHistoryPoint } from '../types/telemetry';

test('buildTelemetryCsv outputs all 18 headers and accurate formatted rows', () => {
  const sample: ImuHistoryPoint[] = [
    {
      timeSec: 1.25,
      ax: 0.12345,
      ay: -0.5,
      az: 9.80665,
      gx: -1.25,
      gy: 2.5,
      gz: 0,
      mx: 12.3456,
      my: 26.1,
      mz: -40.2,
      rollDeg: -2.15,
      pitchDeg: 1.85,
      yawDeg: 45.125,
      posErrMm: 12.345,
      reprojErrPx: 0.6789,
      driftMm: 10.5,
      isCalibrating: false,
      arucoDetected: true,
    },
    {
      timeSec: 1.33,
      ax: 0,
      ay: 0,
      az: 9.81,
      gx: 0,
      gy: 0,
      gz: 0,
      mx: 10,
      my: 25,
      mz: -41,
      rollDeg: 0,
      pitchDeg: 0,
      yawDeg: 46,
      posErrMm: 5.2,
      reprojErrPx: 0,
      driftMm: 5.2,
      isCalibrating: true,
      arucoDetected: false,
    },
  ];

  const csv = buildTelemetryCsv(sample);
  const lines = csv.trim().split('\n');

  assert.equal(lines.length, 3);
  assert.equal(lines[0], TELEMETRY_CSV_HEADERS.join(','));

  const row1 = lines[1].split(',');
  assert.equal(row1.length, TELEMETRY_CSV_HEADERS.length);
  assert.equal(row1[0], '1.250');
  assert.equal(row1[1], '0.1235');
  assert.equal(row1[13], '12.35');
  assert.equal(row1[14], '0.679');
  assert.equal(row1[15], '10.50');
  assert.equal(row1[16], '0');
  assert.equal(row1[17], '1');

  const row2 = lines[2].split(',');
  assert.equal(row2.length, TELEMETRY_CSV_HEADERS.length);
  assert.equal(row2[16], '1');
  assert.equal(row2[17], '0');
});

test('buildTelemetryCsv handles empty history and non-finite numeric values safely', () => {
  const emptyCsv = buildTelemetryCsv([]);
  assert.equal(emptyCsv, `${TELEMETRY_CSV_HEADERS.join(',')}\n`);

  const badPoint: ImuHistoryPoint = {
    timeSec: 0,
    ax: Number.NaN,
    ay: Number.POSITIVE_INFINITY,
    az: 9.81,
    gx: 0,
    gy: 0,
    gz: 0,
    mx: 0,
    my: 0,
    mz: 0,
    rollDeg: 0,
    pitchDeg: 0,
    yawDeg: 0,
    posErrMm: 0,
    reprojErrPx: 0,
    driftMm: 0,
    isCalibrating: false,
    arucoDetected: true,
  };
  const lines = buildTelemetryCsv([badPoint]).trim().split('\n');
  const cols = lines[1].split(',');
  assert.equal(cols.length, TELEMETRY_CSV_HEADERS.length);
  assert.equal(cols[1], '');
  assert.equal(cols[2], '');
  assert.equal(cols[3], '9.8100');
});

test('formatTelemetryCsvFilename produces clean timestamped .csv filename', () => {
  const d = new Date(2026, 11, 4, 7, 45, 9);
  assert.equal(formatTelemetryCsvFilename(d), 'tank_telemetry_20261204_074509.csv');
});
