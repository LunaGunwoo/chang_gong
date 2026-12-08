import React, { useMemo, useState } from 'react';
import { Crosshair } from 'lucide-react';
import {
  buildDualAxisChartGeometry,
  computeCalibrationAnalyticsSummary,
} from '../simulation/calibrationAnalytics';
import type { CalibrationState, ImuHistoryPoint } from '../types/telemetry';

type SeriesFilter = 'both' | 'position' | 'reprojection';

interface CalibrationAnalyticsSectionProps {
  history: ImuHistoryPoint[];
  calibration: CalibrationState;
  onTriggerCalibration?: () => void;
}

const CHART_DIMS = {
  width: 920,
  height: 244,
  padL: 52,
  padR: 54,
  padT: 20,
  padB: 28,
};

export const CalibrationAnalyticsSection: React.FC<CalibrationAnalyticsSectionProps> = ({
  history,
  calibration,
  onTriggerCalibration,
}) => {
  const [seriesFilter, setSeriesFilter] = useState<SeriesFilter>('both');
  const [hoverIdx, setHoverIdx] = useState<number | null>(null);

  const summary = useMemo(
    () => computeCalibrationAnalyticsSummary(history, calibration),
    [history, calibration]
  );

  const geom = useMemo(
    () => buildDualAxisChartGeometry(history, CHART_DIMS),
    [history]
  );

  const showPosition = seriesFilter === 'both' || seriesFilter === 'position';
  const showReprojection = seriesFilter === 'both' || seriesFilter === 'reprojection';

  const activePoint =
    hoverIdx !== null && hoverIdx >= 0 && hoverIdx < geom.points.length
      ? geom.points[hoverIdx]
      : null;

  const lastPoint = geom.points.length > 0 ? geom.points[geom.points.length - 1] : null;
  const lastDetectedPoint = useMemo(() => {
    for (let i = geom.points.length - 1; i >= 0; i--) {
      if (geom.points[i].reprojY !== null) return geom.points[i];
    }
    return null;
  }, [geom.points]);

  const handleMouseMove = (e: React.MouseEvent<SVGSVGElement>) => {
    if (geom.points.length === 0) return;
    const rect = e.currentTarget.getBoundingClientRect();
    const svgX = ((e.clientX - rect.left) / rect.width) * CHART_DIMS.width;
    const clampedX = Math.max(geom.plotX, Math.min(geom.plotX + geom.plotW, svgX));
    const frac = geom.plotW > 0 ? (clampedX - geom.plotX) / geom.plotW : 0;
    const idx = Math.round(frac * (geom.points.length - 1));
    setHoverIdx(Math.max(0, Math.min(geom.points.length - 1, idx)));
  };

  const isCalibratingNow = calibration.mode === 'CALIBRATING';
  const statusLabel = isCalibratingNow
    ? `[보정중] AT#${Math.max(0, calibration.activeTagIndex)} (${calibration.calibratedTagIds.length}/4)`
    : summary.currentPosErrMm >= summary.autoThresholdMm * 0.8
    ? '[주의] 드리프트 증가'
    : '[정상] 보정 유지';
  const statusTone = isCalibratingNow
    ? 'text-[#B45309]'
    : summary.currentPosErrMm >= summary.autoThresholdMm * 0.8
    ? 'text-[#B45309]'
    : 'text-[#007700]';

  return (
    <section
      className="bg-[#F6F6F6] border border-[#999999]"
      aria-labelledby="calibration-analytics-heading"
      data-testid="calibration-analytics-section"
    >
      <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-3 py-1.5 flex flex-wrap items-center justify-between gap-2">
        <div className="flex flex-wrap items-center gap-2">
          <h2
            id="calibration-analytics-heading"
            className="text-xs font-bold text-[#111111]"
          >
            캘리브레이션 오차 그래프 (ArUco 위치오차 / 재투영오차)
          </h2>
          <span className={`text-[11px] font-mono font-bold ${statusTone}`}>
            {statusLabel}
          </span>
        </div>

        <div className="flex flex-wrap items-center gap-1.5">
          <div
            className="flex items-center gap-1"
            role="group"
            aria-label="캘리브레이션 차트 지표 선택"
          >
            {(
              [
                { id: 'both', label: '전체' },
                { id: 'position', label: '위치오차(mm)' },
                { id: 'reprojection', label: '재투영오차(px)' },
              ] as const
            ).map((opt) => (
              <button
                key={opt.id}
                type="button"
                onClick={() => setSeriesFilter(opt.id)}
                aria-pressed={seriesFilter === opt.id}
                className={`px-2 py-0.5 text-[11px] font-bold border whitespace-nowrap shrink-0 cursor-pointer ${
                  seriesFilter === opt.id
                    ? 'bg-[#2B579A] text-white border-[#1D3E70]'
                    : 'bg-[#ECECEC] hover:bg-[#E0E0E0] text-[#222222] border-[#999999]'
                }`}
              >
                {opt.label}
              </button>
            ))}
          </div>

          {onTriggerCalibration && (
            <button
              type="button"
              onClick={onTriggerCalibration}
              disabled={isCalibratingNow}
              className={`inline-flex items-center gap-1 px-2.5 py-0.5 text-[11px] font-bold border whitespace-nowrap shrink-0 cursor-pointer ${
                isCalibratingNow
                  ? 'bg-[#FFF3CD] text-[#856404] border-[#C9A84C] cursor-wait'
                  : 'bg-[#2B579A] hover:bg-[#20457C] text-white border-[#1D3E70]'
              }`}
            >
              <Crosshair className="w-3 h-3" aria-hidden="true" />
              <span>
                {isCalibratingNow
                  ? `AT#${Math.max(0, calibration.activeTagIndex)} 스캔중...`
                  : 'AprilTag 재보정 실행'}
              </span>
            </button>
          )}
        </div>
      </div>

      <div className="p-2.5">
        <div className="flex flex-wrap items-center justify-between gap-2 pb-1.5 text-[11px]">
          <div className="flex flex-wrap items-center gap-3 text-[#222222]">
            {showPosition && (
              <span className="inline-flex items-center gap-1.5">
                <span className="inline-block w-4 h-0.5 bg-[#1F77B4]" aria-hidden="true" />
                <span>위치오차 (mm, 좌측축)</span>
              </span>
            )}
            {showReprojection && (
              <span className="inline-flex items-center gap-1.5">
                <span
                  className="inline-block w-4 h-0.5 border-t-2 border-dashed border-[#FF7F0E]"
                  aria-hidden="true"
                />
                <span>재투영오차 (px, 우측축)</span>
              </span>
            )}
            <span className="inline-flex items-center gap-1.5 text-[#555555]">
              <span
                className="inline-block w-3 h-2.5 bg-[#FFF3CD] border border-[#D4A017]"
                aria-hidden="true"
              />
              <span>AprilTag 보정구간</span>
            </span>
          </div>

          <div
            className="font-mono tabular-nums text-[11px] text-[#333333]"
            data-testid="calibration-chart-probe"
          >
            {activePoint ? (
              <span>
                t={activePoint.timeSec.toFixed(1)}s |{' '}
                <strong className="text-[#1F77B4]">
                  Pos={activePoint.posErrMm.toFixed(1)}mm
                </strong>{' '}
                |{' '}
                <strong className="text-[#C85A00]">
                  Reproj=
                  {activePoint.arucoDetected
                    ? `${activePoint.reprojErrPx.toFixed(2)}px`
                    : 'CAL'}
                </strong>
              </span>
            ) : (
              <span className="text-[#666666]">
                그래프에 마우스를 올리면 시점별 값을 표시합니다
              </span>
            )}
          </div>
        </div>

        <div className="w-full overflow-x-auto bg-[#FFFFFF] border border-[#999999] p-1">
          {history.length < 2 ? (
            <div className="h-[210px] flex items-center justify-center text-xs text-[#666666]">
              데이터 수집 중...
            </div>
          ) : (
            <svg
              viewBox={`0 0 ${CHART_DIMS.width} ${CHART_DIMS.height}`}
              className="w-full h-auto min-w-[540px] block cursor-crosshair select-none"
              onMouseMove={handleMouseMove}
              onMouseLeave={() => setHoverIdx(null)}
              role="img"
              aria-label="ArUco 위치 오차 및 재투영 오차 시계열 라인 차트"
              data-testid="calibration-analytics-chart"
            >
              <rect
                x={geom.plotX}
                y={geom.plotY}
                width={geom.plotW}
                height={geom.plotH}
                fill="#FFFFFF"
              />

              {geom.leftTicks.map((tk, idx) => {
                const rTick = geom.rightTicks[idx];
                return (
                  <g key={`grid-${idx}`}>
                    <line
                      x1={geom.plotX}
                      y1={tk.pos}
                      x2={geom.plotX + geom.plotW}
                      y2={tk.pos}
                      stroke="#CCCCCC"
                      strokeWidth="0.9"
                      strokeDasharray="3 3"
                    />
                    {showPosition && (
                      <text
                        x={geom.plotX - 7}
                        y={tk.pos + 3.5}
                        textAnchor="end"
                        fontSize="10"
                        fontFamily="Consolas, monospace"
                        fill="#1F77B4"
                      >
                        {tk.label}
                      </text>
                    )}
                    {showReprojection && rTick && (
                      <text
                        x={geom.plotX + geom.plotW + 7}
                        y={rTick.pos + 3.5}
                        textAnchor="start"
                        fontSize="10"
                        fontFamily="Consolas, monospace"
                        fill="#C85A00"
                      >
                        {rTick.label}
                      </text>
                    )}
                  </g>
                );
              })}

              {showPosition && (
                <text
                  x={geom.plotX - 7}
                  y={12}
                  textAnchor="end"
                  fontSize="10"
                  fontFamily="Consolas, monospace"
                  fontWeight="700"
                  fill="#1F77B4"
                >
                  mm
                </text>
              )}
              {showReprojection && (
                <text
                  x={geom.plotX + geom.plotW + 7}
                  y={12}
                  textAnchor="start"
                  fontSize="10"
                  fontFamily="Consolas, monospace"
                  fontWeight="700"
                  fill="#C85A00"
                >
                  px
                </text>
              )}

              {geom.calibrationBands.map((band, idx) => (
                <g key={`cal-band-${idx}`} data-testid="calibration-band">
                  <rect
                    x={band.x}
                    y={geom.plotY}
                    width={band.width}
                    height={geom.plotH}
                    fill="rgba(255, 193, 7, 0.22)"
                  />
                  <line
                    x1={band.x}
                    y1={geom.plotY}
                    x2={band.x}
                    y2={geom.plotY + geom.plotH}
                    stroke="#C88A00"
                    strokeWidth="1"
                    strokeDasharray="3 2"
                  />
                  <text
                    x={band.x + band.width / 2}
                    y={geom.plotY + 13}
                    textAnchor="middle"
                    fontSize="9.5"
                    fontFamily="Malgun Gothic, sans-serif"
                    fontWeight="700"
                    fill="#8A5A00"
                  >
                    {band.completed && band.reductionPct !== null
                      ? `보정 (-${band.reductionPct.toFixed(0)}%)`
                      : '보정중'}
                  </text>
                </g>
              ))}

              {showPosition && (
                <g>
                  <line
                    x1={geom.plotX}
                    y1={geom.thresholdY}
                    x2={geom.plotX + geom.plotW}
                    y2={geom.thresholdY}
                    stroke="#D62728"
                    strokeWidth="1"
                    strokeDasharray="4 3"
                  />
                  <text
                    x={geom.plotX + geom.plotW - 5}
                    y={geom.thresholdY - 4}
                    textAnchor="end"
                    fontSize="9.5"
                    fontFamily="Consolas, monospace"
                    fill="#CC0000"
                    stroke="#FFFFFF"
                    strokeWidth="2.5"
                    paintOrder="stroke"
                  >
                    임계치({summary.autoThresholdMm}mm)
                  </text>
                </g>
              )}

              {showPosition && geom.posLinePath && (
                <path
                  d={geom.posLinePath}
                  fill="none"
                  stroke="#1F77B4"
                  strokeWidth="1.8"
                  data-testid="series-position-error"
                />
              )}

              {showReprojection &&
                geom.reprojSegments.map((seg, idx) => (
                  <path
                    key={`reproj-seg-${idx}`}
                    d={seg}
                    fill="none"
                    stroke="#FF7F0E"
                    strokeWidth="1.7"
                    strokeDasharray={showPosition ? '5 3' : undefined}
                    data-testid="series-reprojection-error"
                  />
                ))}

              {showPosition && lastPoint && (
                <circle cx={lastPoint.x} cy={lastPoint.posErrY} r="3" fill="#1F77B4" />
              )}
              {showReprojection && lastDetectedPoint && lastDetectedPoint.reprojY !== null && (
                <circle
                  cx={lastDetectedPoint.x}
                  cy={lastDetectedPoint.reprojY}
                  r="3"
                  fill="#FF7F0E"
                />
              )}

              <rect
                x={geom.plotX}
                y={geom.plotY}
                width={geom.plotW}
                height={geom.plotH}
                fill="none"
                stroke="#333333"
                strokeWidth="1.1"
              />

              {activePoint && (
                <g>
                  <line
                    x1={activePoint.x}
                    y1={geom.plotY}
                    x2={activePoint.x}
                    y2={geom.plotY + geom.plotH}
                    stroke="#333333"
                    strokeWidth="0.9"
                    strokeDasharray="2 2"
                  />
                  {showPosition && (
                    <circle
                      cx={activePoint.x}
                      cy={activePoint.posErrY}
                      r="4"
                      fill="#1F77B4"
                      stroke="#FFFFFF"
                      strokeWidth="1.5"
                    />
                  )}
                  {showReprojection && activePoint.reprojY !== null && (
                    <circle
                      cx={activePoint.x}
                      cy={activePoint.reprojY}
                      r="4"
                      fill="#FF7F0E"
                      stroke="#FFFFFF"
                      strokeWidth="1.5"
                    />
                  )}
                </g>
              )}

              {geom.xTicks.map((xt, idx) => (
                <text
                  key={`xt-${idx}`}
                  x={xt.pos}
                  y={CHART_DIMS.height - 8}
                  textAnchor={
                    idx === 0
                      ? 'start'
                      : idx === geom.xTicks.length - 1
                      ? 'end'
                      : 'middle'
                  }
                  fontSize="10"
                  fontFamily="Consolas, monospace"
                  fill="#333333"
                >
                  {xt.label}
                </text>
              ))}
            </svg>
          )}
        </div>

        <div className="mt-2 grid grid-cols-2 lg:grid-cols-4 border border-[#999999] bg-[#FFFFFF] divide-x divide-y lg:divide-y-0 divide-[#CCCCCC]">
          <div className="p-2">
            <div className="text-[11px] text-[#555555]">현재 위치오차</div>
            <div className="mt-0.5 font-mono tabular-nums font-bold text-base text-[#1F77B4]">
              {summary.currentPosErrMm.toFixed(1)}{' '}
              <span className="text-xs font-normal text-[#555555]">mm</span>
            </div>
            <div className="text-[10.5px] font-mono tabular-nums text-[#555555]">
              평균 {summary.avgPosErrMm.toFixed(1)} / 최대 {summary.peakPosErrMm.toFixed(1)} mm
            </div>
          </div>

          <div className="p-2">
            <div className="text-[11px] text-[#555555]">현재 재투영오차</div>
            <div className="mt-0.5 font-mono tabular-nums font-bold text-base text-[#C85A00]">
              {summary.currentReprojPx.toFixed(2)}{' '}
              <span className="text-xs font-normal text-[#555555]">px</span>
            </div>
            <div className="text-[10.5px] font-mono tabular-nums text-[#555555]">
              평균 {summary.avgReprojPx.toFixed(2)} / 최대 {summary.peakReprojPx.toFixed(2)} px
            </div>
          </div>

          <div className="p-2">
            <div className="text-[11px] text-[#555555]">드리프트 속도</div>
            <div className="mt-0.5 font-mono tabular-nums font-bold text-base text-[#111111]">
              {summary.driftRateMmPerSec >= 0 ? '+' : ''}
              {summary.driftRateMmPerSec.toFixed(2)}{' '}
              <span className="text-xs font-normal text-[#555555]">mm/s</span>
            </div>
            <div className="text-[10.5px] font-mono tabular-nums text-[#555555]">
              누적 {calibration.driftMm.toFixed(1)} / {summary.autoThresholdMm} mm
            </div>
          </div>

          <div className="p-2">
            <div className="text-[11px] text-[#555555]">최근 보정 결과</div>
            {summary.lastCompletedEvent &&
            summary.lastCompletedEvent.reductionMm !== null &&
            summary.lastCompletedEvent.reductionPct !== null ? (
              <>
                <div className="mt-0.5 font-mono tabular-nums font-bold text-base text-[#1D7A3A]">
                  -{summary.lastCompletedEvent.reductionMm.toFixed(1)} mm{' '}
                  <span className="text-xs">
                    (-{summary.lastCompletedEvent.reductionPct.toFixed(0)}%)
                  </span>
                </div>
                <div className="text-[10.5px] font-mono tabular-nums text-[#555555]">
                  {summary.lastCompletedEvent.beforeErrMm?.toFixed(1)}→
                  {summary.lastCompletedEvent.afterErrMm?.toFixed(1)}mm (총 {summary.totalCalibrationCount}회)
                </div>
              </>
            ) : (
              <>
                <div className="mt-0.5 font-mono tabular-nums font-bold text-base text-[#111111]">
                  {summary.totalCalibrationCount}{' '}
                  <span className="text-xs font-normal text-[#555555]">회 완료</span>
                </div>
                <div className="text-[10.5px] font-mono tabular-nums text-[#555555]">
                  재보정 시 전후 오차 감소율 표시
                </div>
              </>
            )}
          </div>
        </div>
      </div>
    </section>
  );
};
