import type { ImuHistoryPoint } from '../types/telemetry';

export const TELEMETRY_CSV_HEADERS = [
  'time_s',
  'ax_mps2',
  'ay_mps2',
  'az_mps2',
  'gx_dps',
  'gy_dps',
  'gz_dps',
  'mx_uT',
  'my_uT',
  'mz_uT',
  'roll_deg',
  'pitch_deg',
  'yaw_deg',
  'aruco_pos_err_mm',
  'aruco_reproj_err_px',
  'drift_mm',
  'is_calibrating',
  'aruco_detected',
] as const;

function fmtNum(value: number, decimals: number): string {
  return Number.isFinite(value) ? value.toFixed(decimals) : '';
}

/**
 * Serializes the telemetry history array into a clean RFC-4180 CSV string
 * containing all 9-axis IMU, attitude, ArUco error, and AprilTag calibration columns.
 */
export function buildTelemetryCsv(history: readonly ImuHistoryPoint[]): string {
  const headerLine = TELEMETRY_CSV_HEADERS.join(',');
  if (history.length === 0) {
    return `${headerLine}\n`;
  }

  const rows = history.map((h) =>
    [
      fmtNum(h.timeSec, 3),
      fmtNum(h.ax, 4),
      fmtNum(h.ay, 4),
      fmtNum(h.az, 4),
      fmtNum(h.gx, 3),
      fmtNum(h.gy, 3),
      fmtNum(h.gz, 3),
      fmtNum(h.mx, 3),
      fmtNum(h.my, 3),
      fmtNum(h.mz, 3),
      fmtNum(h.rollDeg, 3),
      fmtNum(h.pitchDeg, 3),
      fmtNum(h.yawDeg, 3),
      fmtNum(h.posErrMm, 2),
      fmtNum(h.reprojErrPx, 3),
      fmtNum(h.driftMm, 2),
      h.isCalibrating ? '1' : '0',
      h.arucoDetected ? '1' : '0',
    ].join(',')
  );

  return `${headerLine}\n${rows.join('\n')}\n`;
}

/**
 * Formats a clean, filesystem-safe UTC/local timestamped CSV filename.
 */
export function formatTelemetryCsvFilename(date: Date = new Date()): string {
  const pad = (n: number) => String(n).padStart(2, '0');
  const y = date.getFullYear();
  const m = pad(date.getMonth() + 1);
  const d = pad(date.getDate());
  const hh = pad(date.getHours());
  const mm = pad(date.getMinutes());
  const ss = pad(date.getSeconds());
  return `tank_telemetry_${y}${m}${d}_${hh}${mm}${ss}.csv`;
}

/**
 * Triggers a browser file download of the current telemetry history array as a UTF-8 CSV file.
 * Returns the exported row count and filename (or null if history is empty).
 */
export function downloadTelemetryCsv(
  history: readonly ImuHistoryPoint[],
  date: Date = new Date()
): { filename: string; rowCount: number } | null {
  if (history.length === 0) {
    return null;
  }

  const csvContent = buildTelemetryCsv(history);
  const filename = formatTelemetryCsvFilename(date);
  const blob = new Blob([csvContent], { type: 'text/csv;charset=utf-8;' });
  const url = URL.createObjectURL(blob);

  const link = document.createElement('a');
  link.href = url;
  link.download = filename;
  link.style.display = 'none';
  document.body.appendChild(link);
  link.click();
  document.body.removeChild(link);
  // Defer revocation briefly so slower browsers finish initiating the download stream
  window.setTimeout(() => URL.revokeObjectURL(url), 1000);

  return { filename, rowCount: history.length };
}
