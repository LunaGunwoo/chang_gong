import React, { useEffect, useRef, useState } from 'react';
import { Check, Download } from 'lucide-react';
import { CalibrationAnalyticsSection } from './CalibrationAnalyticsSection';
import { downloadTelemetryCsv } from '../utils/exportCsv';
import type {
  ArucoDetectionResult,
  BoatPose,
  CalibrationState,
  Imu9AxisData,
  ImuHistoryPoint,
} from '../types/telemetry';

interface SensorAnalysisViewProps {
  pose: BoatPose;
  imu: Imu9AxisData;
  aruco: ArucoDetectionResult;
  calibration: CalibrationState;
  history: ImuHistoryPoint[];
  onTriggerCalibration?: () => void;
}

interface ChartSeries {
  label: string;
  color: string;
  values: number[];
}

const MultiLineChart: React.FC<{
  title: string;
  unit: string;
  minVal: number;
  maxVal: number;
  series: ChartSeries[];
}> = ({ title, unit, minVal, maxVal, series }) => {
  const w = 540;
  const h = 148;
  const padL = 42;
  const padR = 12;
  const padT = 12;
  const padB = 18;
  const plotW = w - padL - padR;
  const plotH = h - padT - padB;
  const range = Math.max(maxVal - minVal, 0.001);

  const ticks = [maxVal, (maxVal + minVal) / 2, minVal];

  const makePath = (vals: number[]) => {
    if (vals.length < 2) return '';
    return vals
      .map((v, idx) => {
        const x = padL + (idx / (vals.length - 1)) * plotW;
        const clamped = Math.max(minVal, Math.min(maxVal, v));
        const y = padT + plotH - ((clamped - minVal) / range) * plotH;
        return `${idx === 0 ? 'M' : 'L'} ${x.toFixed(1)} ${y.toFixed(1)}`;
      })
      .join(' ');
  };

  return (
    <div className="bg-[#F6F6F6] border border-[#999999]">
      <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-baseline gap-1.5">
          <h3 className="text-xs font-bold text-[#111111]">{title}</h3>
          <span className="text-[11px] font-mono text-[#555555]">({unit})</span>
        </div>
        <div className="flex items-center gap-2.5 text-[11px] font-mono">
          {series.map((s) => {
            const latest = s.values.length > 0 ? s.values[s.values.length - 1] : 0;
            return (
              <span key={s.label} className="inline-flex items-center gap-1 text-[#222222] tabular-nums">
                <span
                  className="inline-block w-2.5 h-0.5"
                  style={{ backgroundColor: s.color }}
                  aria-hidden="true"
                />
                <span>{s.label}:</span>
                <span className="font-bold">
                  {latest >= 0 ? '+' : ''}
                  {latest.toFixed(1)}
                </span>
              </span>
            );
          })}
        </div>
      </div>

      <div className="p-2 bg-[#FFFFFF]">
        <svg viewBox={`0 0 ${w} ${h}`} className="w-full h-auto block">
          <rect x={padL} y={padT} width={plotW} height={plotH} fill="#FFFFFF" />
          {ticks.map((tk, idx) => {
            const y = padT + (idx / (ticks.length - 1)) * plotH;
            return (
              <g key={idx}>
                <line
                  x1={padL}
                  y1={y}
                  x2={w - padR}
                  y2={y}
                  stroke="#CCCCCC"
                  strokeWidth="0.9"
                  strokeDasharray="3 3"
                />
                <text
                  x={padL - 6}
                  y={y + 3}
                  textAnchor="end"
                  fontSize="10"
                  fontFamily="Consolas, monospace"
                  fill="#333333"
                >
                  {tk.toFixed(0)}
                </text>
              </g>
            );
          })}

          {series.map((s) => (
            <path
              key={s.label}
              d={makePath(s.values)}
              fill="none"
              stroke={s.color}
              strokeWidth="1.5"
            />
          ))}

          <rect
            x={padL}
            y={padT}
            width={plotW}
            height={plotH}
            fill="none"
            stroke="#333333"
            strokeWidth="1.1"
          />
        </svg>
      </div>
    </div>
  );
};

export const SensorAnalysisView: React.FC<SensorAnalysisViewProps> = ({
  pose,
  imu,
  aruco,
  calibration,
  history,
  onTriggerCalibration,
}) => {
  const validPosErrs = history.filter((h) => h.posErrMm > 0).map((h) => h.posErrMm);
  const avgPosErrMm =
    validPosErrs.length > 0
      ? validPosErrs.reduce((acc, v) => acc + v, 0) / validPosErrs.length
      : 0;

  const validReproj = history.filter((h) => h.reprojErrPx > 0).map((h) => h.reprojErrPx);
  const avgReprojPx =
    validReproj.length > 0
      ? validReproj.reduce((acc, v) => acc + v, 0) / validReproj.length
      : 0;

  const [exportedRows, setExportedRows] = useState<number | null>(null);
  const feedbackTimerRef = useRef<number | null>(null);

  useEffect(() => {
    return () => {
      if (feedbackTimerRef.current !== null) {
        window.clearTimeout(feedbackTimerRef.current);
      }
    };
  }, []);

  const handleExportCsv = () => {
    const result = downloadTelemetryCsv(history);
    if (!result) return;
    setExportedRows(result.rowCount);
    if (feedbackTimerRef.current !== null) {
      window.clearTimeout(feedbackTimerRef.current);
    }
    feedbackTimerRef.current = window.setTimeout(() => {
      setExportedRows(null);
    }, 2600);
  };

  const fmt = (n: number, d = 3) => `${n >= 0 ? '+' : ''}${n.toFixed(d)}`;

  return (
    <div className="max-w-[1400px] mx-auto w-full p-2.5 space-y-2.5">
      <div className="bg-[#F6F6F6] border border-[#999999] px-3 py-2 flex flex-wrap items-center justify-between gap-3">
        <div>
          <h1 className="text-sm font-bold text-[#111111]">
            센서 / 오차 데이터 분석 (IMU · ArUco · AprilTag)
          </h1>
          <p className="text-[11px] text-[#555555]">
            실시간 시계열 센서 그래프 및 ArUco 위치 추정 오차 로그 확인 / CSV 내보내기
          </p>
        </div>
        <button
          type="button"
          onClick={handleExportCsv}
          disabled={history.length === 0}
          data-testid="analysis-export-csv-btn"
          className={`inline-flex items-center gap-1.5 px-3 py-1.5 text-xs font-bold border whitespace-nowrap shrink-0 cursor-pointer ${
            history.length === 0
              ? 'bg-[#E5E5E5] border-[#BBBBBB] text-[#888888] cursor-not-allowed'
              : exportedRows !== null
              ? 'bg-[#1D7A3A] border-[#125226] text-white'
              : 'bg-[#2B579A] hover:bg-[#20457C] border-[#1D3E70] text-white'
          }`}
        >
          {exportedRows !== null ? (
            <>
              <Check className="w-3.5 h-3.5" aria-hidden="true" />
              <span>CSV 저장 완료 ({exportedRows}건)</span>
            </>
          ) : (
            <>
              <Download className="w-3.5 h-3.5" aria-hidden="true" />
              <span>CSV 저장 ({history.length}건)</span>
            </>
          )}
        </button>
      </div>

      <div className="grid grid-cols-2 lg:grid-cols-4 gap-2">
        <div className="bg-[#FFFFFF] border border-[#999999] p-2.5">
          <div className="text-[11px] text-[#555555]">평균 ArUco 위치오차</div>
          <div className="mt-0.5 font-mono tabular-nums font-bold text-xl text-[#111111]">
            {avgPosErrMm.toFixed(1)}{' '}
            <span className="text-xs font-normal text-[#555555]">mm</span>
          </div>
        </div>

        <div className="bg-[#FFFFFF] border border-[#999999] p-2.5">
          <div className="text-[11px] text-[#555555]">평균 재투영오차</div>
          <div className="mt-0.5 font-mono tabular-nums font-bold text-xl text-[#111111]">
            {avgReprojPx.toFixed(2)}{' '}
            <span className="text-xs font-normal text-[#555555]">px</span>
          </div>
        </div>

        <div className="bg-[#FFFFFF] border border-[#999999] p-2.5">
          <div className="text-[11px] text-[#555555]">지자기 크기 |B|</div>
          <div className="mt-0.5 font-mono tabular-nums font-bold text-xl text-[#111111]">
            {Math.hypot(imu.mag.x, imu.mag.y, imu.mag.z).toFixed(1)}{' '}
            <span className="text-xs font-normal text-[#555555]">µT</span>
          </div>
        </div>

        <div className="bg-[#FFFFFF] border border-[#999999] p-2.5">
          <div className="text-[11px] text-[#555555]">누적 샘플 수</div>
          <div className="mt-0.5 font-mono tabular-nums font-bold text-xl text-[#111111]">
            {history.length}{' '}
            <span className="text-xs font-normal text-[#555555]">frames</span>
          </div>
        </div>
      </div>

      <CalibrationAnalyticsSection
        history={history}
        calibration={calibration}
        onTriggerCalibration={onTriggerCalibration}
      />

      <div className="grid grid-cols-1 lg:grid-cols-2 gap-2.5">
        <MultiLineChart
          title="3축 가속도계 (Accelerometer)"
          unit="m/s²"
          minVal={-5}
          maxVal={14}
          series={[
            { label: 'Ax', color: '#D62728', values: history.map((h) => h.ax) },
            { label: 'Ay', color: '#2CA02C', values: history.map((h) => h.ay) },
            { label: 'Az', color: '#1F77B4', values: history.map((h) => h.az) },
          ]}
        />
        <MultiLineChart
          title="3축 자이로스코프 (Gyroscope)"
          unit="°/s"
          minVal={-45}
          maxVal={45}
          series={[
            { label: 'Gx', color: '#D62728', values: history.map((h) => h.gx) },
            { label: 'Gy', color: '#2CA02C', values: history.map((h) => h.gy) },
            { label: 'Gz', color: '#1F77B4', values: history.map((h) => h.gz) },
          ]}
        />
        <MultiLineChart
          title="3축 지자기계 (Magnetometer)"
          unit="µT"
          minVal={-55}
          maxVal={55}
          series={[
            { label: 'Mx', color: '#D62728', values: history.map((h) => h.mx) },
            { label: 'My', color: '#2CA02C', values: history.map((h) => h.my) },
            { label: 'Mz', color: '#1F77B4', values: history.map((h) => h.mz) },
          ]}
        />
        <MultiLineChart
          title="보트 자세각 (Roll / Pitch)"
          unit="deg"
          minVal={-25}
          maxVal={25}
          series={[
            { label: 'Roll', color: '#1F77B4', values: history.map((h) => h.rollDeg) },
            { label: 'Pitch', color: '#FF7F0E', values: history.map((h) => h.pitchDeg) },
          ]}
        />
      </div>

      <div className="bg-[#F6F6F6] border border-[#999999]">
        <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex items-center justify-between">
          <h3 className="text-xs font-bold text-[#111111]">
            실측 좌표 vs ArUco 추정값 비교
          </h3>
          <span className="text-[11px] font-mono text-[#444444]">
            좌표계: Tank ENU (Z-Up)
          </span>
        </div>
        <div className="p-2 overflow-x-auto bg-[#FFFFFF]">
          <table className="w-full border-collapse border border-[#999999] text-xs">
            <thead>
              <tr className="bg-[#EAEAEA] text-[#222222]">
                <th className="border border-[#999999] px-3 py-1.5 text-left font-bold">
                  축 (Axis)
                </th>
                <th className="border border-[#999999] px-3 py-1.5 text-right font-bold">
                  실측 좌표 (m)
                </th>
                <th className="border border-[#999999] px-3 py-1.5 text-right font-bold">
                  ArUco 추정 (m)
                </th>
                <th className="border border-[#999999] px-3 py-1.5 text-right font-bold">
                  편차 Δ (mm)
                </th>
              </tr>
            </thead>
            <tbody className="font-mono tabular-nums text-[#111111]">
              {(
                [
                  { axis: 'X (길이)', gt: pose.x, est: aruco.estimatedGlobalPos.x },
                  { axis: 'Y (폭)', gt: pose.y, est: aruco.estimatedGlobalPos.y },
                  { axis: 'Z (수면고도)', gt: pose.z, est: aruco.estimatedGlobalPos.z },
                ] as const
              ).map((row, idx) => {
                const diffMm = (row.est - row.gt) * 1000;
                return (
                  <tr key={row.axis} className={idx % 2 === 1 ? 'bg-[#F8F8F8]' : 'bg-[#FFFFFF]'}>
                    <td className="border border-[#BBBBBB] px-3 py-1.5 font-sans font-bold text-[#222222]">
                      {row.axis}
                    </td>
                    <td className="border border-[#BBBBBB] px-3 py-1.5 text-right">
                      {fmt(row.gt, 3)}
                    </td>
                    <td className="border border-[#BBBBBB] px-3 py-1.5 text-right">
                      {aruco.detected ? fmt(row.est, 3) : '---'}
                    </td>
                    <td className="border border-[#BBBBBB] px-3 py-1.5 text-right">
                      {aruco.detected ? fmt(diffMm, 1) : '---'}
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
};
