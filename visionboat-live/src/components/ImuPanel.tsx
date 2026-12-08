import React, { useEffect, useRef, useState } from 'react';
import { Check, Download } from 'lucide-react';
import { downloadTelemetryCsv } from '../utils/exportCsv';
import type { Imu9AxisData, ImuHistoryPoint } from '../types/telemetry';

interface ImuPanelProps {
  imu: Imu9AxisData;
  history: ImuHistoryPoint[];
}

type SparkChannel = 'accel' | 'gyro' | 'attitude';

function buildSparkPath(
  values: number[],
  minVal: number,
  maxVal: number,
  width: number,
  height: number
): string {
  if (values.length < 2) return '';
  const range = Math.max(maxVal - minVal, 0.001);
  return values
    .map((v, idx) => {
      const x = (idx / (values.length - 1)) * width;
      const clamped = Math.max(minVal, Math.min(maxVal, v));
      const y = height - ((clamped - minVal) / range) * height;
      return `${idx === 0 ? 'M' : 'L'} ${x.toFixed(1)} ${y.toFixed(1)}`;
    })
    .join(' ');
}

export const ImuPanel: React.FC<ImuPanelProps> = ({ imu, history }) => {
  const [channel, setChannel] = useState<SparkChannel>('accel');
  const [exported, setExported] = useState(false);
  const exportTimerRef = useRef<number | null>(null);

  useEffect(() => {
    return () => {
      if (exportTimerRef.current !== null) {
        window.clearTimeout(exportTimerRef.current);
      }
    };
  }, []);

  const handleExportCsv = () => {
    const res = downloadTelemetryCsv(history);
    if (!res) return;
    setExported(true);
    if (exportTimerRef.current !== null) {
      window.clearTimeout(exportTimerRef.current);
    }
    exportTimerRef.current = window.setTimeout(() => setExported(false), 2200);
  };

  const pitchShift = Math.max(-24, Math.min(24, imu.pitchDeg * 0.9));
  const heading360 = ((imu.yawDeg % 360) + 360) % 360;

  const sparkW = 280;
  const sparkH = 38;

  const series = (() => {
    if (channel === 'accel') {
      return {
        min: -5,
        max: 14,
        unit: 'm/s²',
        lines: [
          { key: 'ax', color: '#D62728', values: history.map((h) => h.ax) },
          { key: 'ay', color: '#2CA02C', values: history.map((h) => h.ay) },
          { key: 'az', color: '#1F77B4', values: history.map((h) => h.az) },
        ],
      };
    }
    if (channel === 'gyro') {
      return {
        min: -45,
        max: 45,
        unit: '°/s',
        lines: [
          { key: 'gx', color: '#D62728', values: history.map((h) => h.gx) },
          { key: 'gy', color: '#2CA02C', values: history.map((h) => h.gy) },
          { key: 'gz', color: '#1F77B4', values: history.map((h) => h.gz) },
        ],
      };
    }
    return {
      min: -25,
      max: 25,
      unit: '°',
      lines: [
        { key: 'Roll', color: '#1F77B4', values: history.map((h) => h.rollDeg) },
        { key: 'Pitch', color: '#FF7F0E', values: history.map((h) => h.pitchDeg) },
      ],
    };
  })();

  const fmt = (n: number, digits = 2) => `${n >= 0 ? '+' : ''}${n.toFixed(digits)}`;

  return (
    <section className="bg-[#F6F6F6] border border-[#999999]" data-testid="imu-panel">
      <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex items-center justify-between gap-2">
        <h2 className="text-xs font-bold text-[#111111]">
          IMU 센서값 (9축)
        </h2>
        <div className="flex items-center gap-1.5 shrink-0">
          <span className="text-[10.5px] font-mono tabular-nums text-[#444444]">
            {imu.tempC.toFixed(1)}°C
          </span>
          <button
            type="button"
            onClick={handleExportCsv}
            disabled={history.length === 0}
            aria-label="시계열 텔레메트리 CSV 다운로드"
            data-testid="console-export-csv-btn"
            className={`inline-flex items-center gap-1 px-1.5 py-0.5 text-[10px] font-bold border whitespace-nowrap shrink-0 cursor-pointer ${
              history.length === 0
                ? 'bg-[#E5E5E5] border-[#BBBBBB] text-[#888888] cursor-not-allowed'
                : exported
                ? 'bg-[#1D7A3A] border-[#125226] text-white'
                : 'bg-[#ECECEC] hover:bg-[#DFDFDF] border-[#888888] text-[#111111]'
            }`}
          >
            {exported ? (
              <>
                <Check className="w-2.5 h-2.5" aria-hidden="true" />
                <span>저장됨</span>
              </>
            ) : (
              <>
                <Download className="w-2.5 h-2.5" aria-hidden="true" />
                <span>CSV</span>
              </>
            )}
          </button>
        </div>
      </div>

      <div className="p-2 space-y-1.5">
        <div className="flex items-center gap-2">
          <svg
            viewBox="0 0 88 88"
            className="w-[40px] h-[40px] shrink-0 border border-[#777777] bg-[#FFFFFF]"
            role="img"
            aria-label="IMU 롤 피치 인공수평계"
          >
            <defs>
              <clipPath id="horizonClip">
                <rect x="2" y="2" width="84" height="84" />
              </clipPath>
            </defs>
            <g clipPath="url(#horizonClip)">
              <g transform={`translate(44, 44) rotate(${-imu.rollDeg}) translate(0, ${pitchShift})`}>
                <rect x="-70" y="-70" width="140" height="70" fill="#CFE4F5" />
                <rect x="-70" y="0" width="140" height="70" fill="#3B6E8C" />
                <line x1="-70" y1="0" x2="70" y2="0" stroke="#FFFFFF" strokeWidth="1.5" />
              </g>
            </g>
            <line x1="20" y1="44" x2="36" y2="44" stroke="#FF3300" strokeWidth="2.2" />
            <line x1="52" y1="44" x2="68" y2="44" stroke="#FF3300" strokeWidth="2.2" />
            <circle cx="44" cy="44" r="2.2" fill="#FF3300" />
          </svg>

          <div className="flex-1 grid grid-cols-3 border border-[#BBBBBB] bg-[#FFFFFF] divide-x divide-[#CCCCCC]">
            <div className="px-1.5 py-0.5">
              <div className="text-[10px] text-[#555555]">Roll</div>
              <div className="text-[11.5px] font-mono tabular-nums font-bold text-[#111111]">
                {fmt(imu.rollDeg, 1)}°
              </div>
            </div>
            <div className="px-1.5 py-0.5">
              <div className="text-[10px] text-[#555555]">Pitch</div>
              <div className="text-[11.5px] font-mono tabular-nums font-bold text-[#111111]">
                {fmt(imu.pitchDeg, 1)}°
              </div>
            </div>
            <div className="px-1.5 py-0.5">
              <div className="text-[10px] text-[#555555]">Yaw</div>
              <div className="text-[11.5px] font-mono tabular-nums font-bold text-[#111111]">
                {heading360.toFixed(0)}°
              </div>
            </div>
          </div>
        </div>

        <table className="w-full border-collapse border border-[#999999] bg-[#FFFFFF] text-[11px] font-mono tabular-nums">
          <thead>
            <tr className="bg-[#E9E9E9] text-[10px] text-[#333333]">
              <th className="border border-[#BBBBBB] px-1.5 py-0.5 text-left font-sans font-bold">
                항목
              </th>
              <th className="border border-[#BBBBBB] px-1.5 py-0.5 text-right text-[#CC0000]">X</th>
              <th className="border border-[#BBBBBB] px-1.5 py-0.5 text-right text-[#007700]">Y</th>
              <th className="border border-[#BBBBBB] px-1.5 py-0.5 text-right text-[#1F77B4]">Z</th>
            </tr>
          </thead>
          <tbody>
            <tr>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 font-sans text-[10.5px] text-[#333333]">
                가속도(m/s²)
              </td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.accel.x)}</td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.accel.y)}</td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.accel.z)}</td>
            </tr>
            <tr className="bg-[#FAFAFA]">
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 font-sans text-[10.5px] text-[#333333]">
                자이로(°/s)
              </td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.gyro.x, 1)}</td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.gyro.y, 1)}</td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.gyro.z, 1)}</td>
            </tr>
            <tr>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 font-sans text-[10.5px] text-[#333333]">
                지자기(µT)
              </td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.mag.x, 1)}</td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.mag.y, 1)}</td>
              <td className="border border-[#CCCCCC] px-1.5 py-0.5 text-right">{fmt(imu.mag.z, 1)}</td>
            </tr>
          </tbody>
        </table>

        <div>
          <div className="flex items-center justify-between gap-2 mb-1">
            <div className="flex items-center gap-1">
              {(
                [
                  { id: 'accel', label: '가속도' },
                  { id: 'gyro', label: '자이로' },
                  { id: 'attitude', label: '자세각' },
                ] as const
              ).map((tab) => (
                <button
                  key={tab.id}
                  type="button"
                  onClick={() => setChannel(tab.id)}
                  className={`px-2 py-0.5 text-[10px] font-bold border cursor-pointer whitespace-nowrap shrink-0 ${
                    channel === tab.id
                      ? 'bg-[#2B579A] text-white border-[#1D3E70]'
                      : 'bg-[#ECECEC] hover:bg-[#E0E0E0] text-[#222222] border-[#999999]'
                  }`}
                >
                  {tab.label}
                </button>
              ))}
            </div>
            <span className="text-[10px] font-mono text-[#555555]">단위: {series.unit}</span>
          </div>

          <div className="border border-[#666666] bg-[#FFFFFF] p-0.5">
            <svg viewBox={`0 0 ${sparkW} ${sparkH}`} className="w-full h-[38px] block">
              <line
                x1="0"
                y1={sparkH / 2}
                x2={sparkW}
                y2={sparkH / 2}
                stroke="#CCCCCC"
                strokeWidth="0.8"
                strokeDasharray="3 3"
              />
              {series.lines.map((ln) => (
                <path
                  key={ln.key}
                  d={buildSparkPath(ln.values, series.min, series.max, sparkW, sparkH)}
                  fill="none"
                  stroke={ln.color}
                  strokeWidth="1.3"
                />
              ))}
            </svg>
          </div>
        </div>
      </div>
    </section>
  );
};
