import { CALIBRATION_AUTO_DRIFT_THRESHOLD_MM } from './kinematics';
import type { CalibrationState, ImuHistoryPoint } from '../types/telemetry';

export interface CalibrationEventBand {
  startIdx: number;
  endIdx: number;
  startTimeSec: number;
  endTimeSec: number;
  beforeErrMm: number | null;
  afterErrMm: number | null;
  reductionMm: number | null;
  reductionPct: number | null;
  completed: boolean;
}

export interface CalibrationAnalyticsSummary {
  sampleCount: number;
  validDetectionCount: number;
  currentPosErrMm: number;
  avgPosErrMm: number;
  peakPosErrMm: number;
  currentReprojPx: number;
  avgReprojPx: number;
  peakReprojPx: number;
  driftRateMmPerSec: number;
  calibrationEvents: CalibrationEventBand[];
  lastCompletedEvent: CalibrationEventBand | null;
  totalCalibrationCount: number;
  autoThresholdMm: number;
}

export interface ChartDimensions {
  width: number;
  height: number;
  padL: number;
  padR: number;
  padT: number;
  padB: number;
}

export interface ChartTick {
  value: number;
  pos: number;
  label: string;
}

export interface ChartSamplePoint {
  index: number;
  x: number;
  posErrY: number;
  reprojY: number | null;
  timeSec: number;
  posErrMm: number;
  reprojErrPx: number;
  driftMm: number;
  isCalibrating: boolean;
  arucoDetected: boolean;
}

export interface DualAxisCalibrationChartGeometry {
  plotX: number;
  plotY: number;
  plotW: number;
  plotH: number;
  posMaxMm: number;
  reprojMaxPx: number;
  thresholdY: number;
  posLinePath: string;
  posAreaPath: string;
  reprojSegments: string[];
  leftTicks: ChartTick[];
  rightTicks: ChartTick[];
  xTicks: ChartTick[];
  calibrationBands: Array<{
    x: number;
    width: number;
    completed: boolean;
    reductionPct: number | null;
  }>;
  points: ChartSamplePoint[];
}

/**
 * Extracts contiguous AprilTag recalibration sweep spans from history and measures
 * before/after ArUco position error drop for each completed sweep.
 */
export function extractCalibrationEvents(history: ImuHistoryPoint[]): CalibrationEventBand[] {
  const events: CalibrationEventBand[] = [];
  let i = 0;

  while (i < history.length) {
    if (!history[i].isCalibrating) {
      i++;
      continue;
    }

    const startIdx = i;
    while (i < history.length && history[i].isCalibrating) {
      i++;
    }
    const endIdx = i - 1;
    const completed = i < history.length;

    // Measure pre-calibration error from the nearest prior sample (preferring detected ArUco)
    let beforeErrMm: number | null = null;
    for (let j = startIdx - 1; j >= Math.max(0, startIdx - 6); j--) {
      if (history[j].arucoDetected || beforeErrMm === null) {
        beforeErrMm = history[j].posErrMm;
        if (history[j].arucoDetected) break;
      }
    }

    // Measure post-calibration error from the first few samples after sweep ends
    let afterErrMm: number | null = null;
    if (completed) {
      for (let j = endIdx + 1; j < Math.min(history.length, endIdx + 8); j++) {
        if (history[j].arucoDetected || afterErrMm === null) {
          afterErrMm = history[j].posErrMm;
          if (history[j].arucoDetected) break;
        }
      }
    }

    let reductionMm: number | null = null;
    let reductionPct: number | null = null;
    if (beforeErrMm !== null && afterErrMm !== null && beforeErrMm > 0.1) {
      reductionMm = Math.max(0, beforeErrMm - afterErrMm);
      reductionPct = (reductionMm / beforeErrMm) * 100;
    }

    events.push({
      startIdx,
      endIdx,
      startTimeSec: history[startIdx].timeSec,
      endTimeSec: history[endIdx].timeSec,
      beforeErrMm,
      afterErrMm,
      reductionMm,
      reductionPct,
      completed,
    });
  }

  return events;
}

/**
 * Computes summary statistics for Calibration Analytics: current/avg/peak ArUco
 * position error (mm) and reprojection error (px), drift rate (mm/s), and recent correction gain.
 */
export function computeCalibrationAnalyticsSummary(
  history: ImuHistoryPoint[],
  calibration: CalibrationState
): CalibrationAnalyticsSummary {
  const sampleCount = history.length;
  const detectedSamples = history.filter((h) => h.arucoDetected && h.reprojErrPx > 0);
  const posSamples = history.filter((h) => Number.isFinite(h.posErrMm) && h.posErrMm >= 0);

  const currentSample = sampleCount > 0 ? history[sampleCount - 1] : null;
  const lastDetected =
    detectedSamples.length > 0 ? detectedSamples[detectedSamples.length - 1] : null;

  const currentPosErrMm = currentSample ? currentSample.posErrMm : calibration.driftMm;
  const avgPosErrMm =
    posSamples.length > 0
      ? posSamples.reduce((acc, s) => acc + s.posErrMm, 0) / posSamples.length
      : 0;
  const peakPosErrMm =
    posSamples.length > 0
      ? posSamples.reduce((m, s) => Math.max(m, s.posErrMm), 0)
      : 0;

  const currentReprojPx = lastDetected ? lastDetected.reprojErrPx : 0;
  const avgReprojPx =
    detectedSamples.length > 0
      ? detectedSamples.reduce((acc, s) => acc + s.reprojErrPx, 0) / detectedSamples.length
      : 0;
  const peakReprojPx =
    detectedSamples.length > 0
      ? detectedSamples.reduce((m, s) => Math.max(m, s.reprojErrPx), 0)
      : 0;

  // Compute recent drift slope (mm/s) using the contiguous trailing TRACKING segment
  const trailingTracking: ImuHistoryPoint[] = [];
  for (let i = history.length - 1; i >= 0; i--) {
    if (history[i].isCalibrating) break;
    trailingTracking.push(history[i]);
    if (trailingTracking.length >= 25) break;
  }
  trailingTracking.reverse();

  let driftRateMmPerSec = 0;
  if (trailingTracking.length >= 2) {
    const first = trailingTracking[0];
    const last = trailingTracking[trailingTracking.length - 1];
    const dt = last.timeSec - first.timeSec;
    if (dt > 0.15) {
      driftRateMmPerSec = (last.driftMm - first.driftMm) / dt;
    }
  }

  const calibrationEvents = extractCalibrationEvents(history);
  const completedEvents = calibrationEvents.filter(
    (ev) => ev.completed && ev.reductionMm !== null
  );
  const lastCompletedEvent =
    completedEvents.length > 0 ? completedEvents[completedEvents.length - 1] : null;

  return {
    sampleCount,
    validDetectionCount: detectedSamples.length,
    currentPosErrMm,
    avgPosErrMm,
    peakPosErrMm,
    currentReprojPx,
    avgReprojPx,
    peakReprojPx,
    driftRateMmPerSec,
    calibrationEvents,
    lastCompletedEvent,
    totalCalibrationCount: calibration.calibrationCount,
    autoThresholdMm: CALIBRATION_AUTO_DRIFT_THRESHOLD_MM,
  };
}

/**
 * Computes auto-scaled dual-axis SVG line chart coordinates for Position Error (mm, left Y)
 * and Reprojection Error (px, right Y) over time, including shaded calibration bands.
 */
export function buildDualAxisChartGeometry(
  history: ImuHistoryPoint[],
  dims: ChartDimensions
): DualAxisCalibrationChartGeometry {
  const plotX = dims.padL;
  const plotY = dims.padT;
  const plotW = Math.max(dims.width - dims.padL - dims.padR, 10);
  const plotH = Math.max(dims.height - dims.padT - dims.padB, 10);

  const maxObservedPos = history.reduce((m, h) => Math.max(m, h.posErrMm), 0);
  const maxObservedReproj = history.reduce(
    (m, h) => (h.arucoDetected ? Math.max(m, h.reprojErrPx) : m),
    0
  );

  // Keep threshold (25mm) comfortably inside Y-range with crisp rounded ceiling
  const posMaxMm = Math.max(30, Math.ceil((maxObservedPos + 3) / 5) * 5);
  const reprojMaxPx = Math.max(1.6, Math.ceil((maxObservedReproj + 0.2) / 0.4) * 0.4);

  const n = history.length;
  const xForIndex = (idx: number) =>
    n <= 1 ? plotX : plotX + (idx / (n - 1)) * plotW;

  const yForPos = (mm: number) => {
    const ratio = Math.max(0, Math.min(1, mm / posMaxMm));
    return plotY + plotH - ratio * plotH;
  };

  const yForReproj = (px: number) => {
    const ratio = Math.max(0, Math.min(1, px / reprojMaxPx));
    return plotY + plotH - ratio * plotH;
  };

  const points: ChartSamplePoint[] = history.map((h, idx) => ({
    index: idx,
    x: xForIndex(idx),
    posErrY: yForPos(h.posErrMm),
    reprojY: !h.isCalibrating && h.arucoDetected && h.reprojErrPx > 0 ? yForReproj(h.reprojErrPx) : null,
    timeSec: h.timeSec,
    posErrMm: h.posErrMm,
    reprojErrPx: h.reprojErrPx,
    driftMm: h.driftMm,
    isCalibrating: h.isCalibrating,
    arucoDetected: h.arucoDetected,
  }));

  // Position error continuous line + area fill
  let posLinePath = '';
  let posAreaPath = '';
  if (points.length >= 2) {
    posLinePath = points
      .map((pt, idx) => `${idx === 0 ? 'M' : 'L'} ${pt.x.toFixed(1)} ${pt.posErrY.toFixed(1)}`)
      .join(' ');
    const baseY = (plotY + plotH).toFixed(1);
    posAreaPath = `${posLinePath} L ${points[points.length - 1].x.toFixed(1)} ${baseY} L ${points[0].x.toFixed(1)} ${baseY} Z`;
  }

  // Reprojection error path segmented cleanly across non-detection / calibration sweeps
  const reprojSegments: string[] = [];
  let currentSeg: string[] = [];
  for (const pt of points) {
    if (pt.reprojY !== null) {
      currentSeg.push(
        `${currentSeg.length === 0 ? 'M' : 'L'} ${pt.x.toFixed(1)} ${pt.reprojY.toFixed(1)}`
      );
    } else if (currentSeg.length > 0) {
      if (currentSeg.length >= 2) {
        reprojSegments.push(currentSeg.join(' '));
      }
      currentSeg = [];
    }
  }
  if (currentSeg.length >= 2) {
    reprojSegments.push(currentSeg.join(' '));
  }

  // Left & right Y-axis ticks (4 horizontal grid steps)
  const gridSteps = 4;
  const leftTicks: ChartTick[] = [];
  const rightTicks: ChartTick[] = [];
  for (let s = 0; s <= gridSteps; s++) {
    const frac = s / gridSteps; // 0 = top, 1 = bottom
    const y = plotY + frac * plotH;
    const posVal = posMaxMm * (1 - frac);
    const repVal = reprojMaxPx * (1 - frac);
    leftTicks.push({
      value: posVal,
      pos: y,
      label: posVal.toFixed(0),
    });
    rightTicks.push({
      value: repVal,
      pos: y,
      label: repVal.toFixed(1),
    });
  }

  // X-axis time ticks (up to 5 evenly spaced labels)
  const xTicks: ChartTick[] = [];
  if (points.length >= 2) {
    const tickCount = Math.min(5, points.length);
    for (let k = 0; k < tickCount; k++) {
      const idx = Math.round((k / (tickCount - 1)) * (points.length - 1));
      const pt = points[idx];
      xTicks.push({
        value: pt.timeSec,
        pos: pt.x,
        label: `T+${pt.timeSec.toFixed(1)}s`,
      });
    }
  } else if (points.length === 1) {
    xTicks.push({
      value: points[0].timeSec,
      pos: points[0].x,
      label: `T+${points[0].timeSec.toFixed(1)}s`,
    });
  }

  // Shaded calibration bands
  const events = extractCalibrationEvents(history);
  const minBandWidth = Math.max(6, n > 1 ? plotW / (n - 1) : 8);
  const calibrationBands = events.map((ev) => {
    const xStart = xForIndex(ev.startIdx);
    const xEnd = xForIndex(ev.endIdx);
    return {
      x: xStart,
      width: Math.max(minBandWidth, xEnd - xStart),
      completed: ev.completed,
      reductionPct: ev.reductionPct,
    };
  });

  return {
    plotX,
    plotY,
    plotW,
    plotH,
    posMaxMm,
    reprojMaxPx,
    thresholdY: yForPos(CALIBRATION_AUTO_DRIFT_THRESHOLD_MM),
    posLinePath,
    posAreaPath,
    reprojSegments,
    leftTicks,
    rightTicks,
    xTicks,
    calibrationBands,
    points,
  };
}
