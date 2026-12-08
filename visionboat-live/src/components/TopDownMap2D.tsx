import React, { useMemo } from 'react';
import {
  FLOOR_CARDINAL_APRILTAGS,
  FLOOR_TAG_CENTROID_RADIUS_M,
  FLOOR_TAG_OUTER_M,
} from '../scene/buildModels';
import {
  CORNER_APRILTAGS,
  MAX_NAV_RADIUS_M,
  TANK_DIMENSIONS,
  clamp,
  computeCameraWaterFootprint,
} from '../simulation/kinematics';
import type {
  ArucoDetectionResult,
  BoatPose,
  CalibrationState,
  CameraRigState,
  MapPlacementMode,
  MissionEntities,
  TrailPoint,
} from '../types/telemetry';

interface TopDownMap2DProps {
  pose: BoatPose;
  cameraRig: CameraRigState;
  aruco: ArucoDetectionResult;
  calibration: CalibrationState;
  mission: MissionEntities;
  trail: TrailPoint[];
  placementMode: MapPlacementMode;
  onPlacementModeChange: (mode: MapPlacementMode) => void;
  onPlaceMissionPoint: (mode: MapPlacementMode, x: number, y: number) => void;
  liveMode?: boolean;
  liveVisibleAnchorIds?: number[];
}

const SVG_W = 320;
const SVG_H = 186;
const CX = SVG_W / 2;
const CY = SVG_H / 2 - 2;
const POOL_R_PX = 68; // represents 0.60 m (120 cm diameter)

function toSvgX(gx: number): number {
  return CX + (gx / TANK_DIMENSIONS.radius) * POOL_R_PX;
}

function toSvgY(gy: number): number {
  return CY - (gy / TANK_DIMENSIONS.radius) * POOL_R_PX;
}

export const TopDownMap2D: React.FC<TopDownMap2DProps> = ({
  pose,
  cameraRig,
  aruco,
  calibration,
  mission,
  trail,
  placementMode,
  onPlacementModeChange,
  onPlaceMissionPoint,
  liveMode = false,
  liveVisibleAnchorIds = [],
}) => {
  const footprintPoints = useMemo(() => {
    const pts = computeCameraWaterFootprint(cameraRig);
    return pts.map((p) => `${toSvgX(p.x).toFixed(1)},${toSvgY(p.y).toFixed(1)}`).join(' ');
  }, [cameraRig]);

  const trailPath = useMemo(() => {
    if (trail.length < 2) return '';
    return trail
      .map(
        (pt, idx) =>
          `${idx === 0 ? 'M' : 'L'} ${toSvgX(pt.x).toFixed(1)} ${toSvgY(pt.y).toFixed(1)}`
      )
      .join(' ');
  }, [trail]);

  const handleSvgClick = (e: React.MouseEvent<SVGSVGElement>) => {
    const rect = e.currentTarget.getBoundingClientRect();
    const relX = ((e.clientX - rect.left) / rect.width) * SVG_W;
    const relY = ((e.clientY - rect.top) / rect.height) * SVG_H;
    let gx = ((relX - CX) / POOL_R_PX) * TANK_DIMENSIONS.radius;
    let gy = ((CY - relY) / POOL_R_PX) * TANK_DIMENSIONS.radius;

    // Clamp inside the circular 120 cm pool navigation boundary
    const r = Math.hypot(gx, gy);
    if (r > MAX_NAV_RADIUS_M) {
      const scale = MAX_NAV_RADIUS_M / r;
      gx *= scale;
      gy *= scale;
    }

    onPlaceMissionPoint(placementMode, Number(gx.toFixed(2)), Number(gy.toFixed(2)));
  };

  const boatX = toSvgX(pose.x);
  const boatY = toSvgY(pose.y);
  const camX = clamp(toSvgX(cameraRig.mountX), 14, SVG_W - 14);
  const camY = clamp(toSvgY(cameraRig.mountY), 14, SVG_H - 14);
  const targetX = toSvgX(mission.rescueTarget.x);
  const targetY = toSvgY(mission.rescueTarget.y);
  const goalX = toSvgX(mission.goalPoint.x);
  const goalY = toSvgY(mission.goalPoint.y);

  const activeCalTag =
    calibration.mode === 'CALIBRATING' && calibration.activeTagIndex >= 0
      ? CORNER_APRILTAGS[calibration.activeTagIndex]
      : null;

  const distTarget = Math.hypot(
    mission.rescueTarget.x - pose.x,
    mission.rescueTarget.y - pose.y
  );
  const distGoal = Math.hypot(mission.goalPoint.x - pose.x, mission.goalPoint.y - pose.y);

  return (
    <section className="bg-[#F6F6F6] border border-[#999999]">
      <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex items-center justify-between gap-2">
        <h2 className="text-xs font-bold text-[#111111]">
          2D 원형 수조 Ø120×30cm
        </h2>
        <div className="flex items-center gap-1">
          <button
            type="button"
            onClick={() => onPlacementModeChange('target')}
            className={`px-1.5 py-0.5 text-[10px] font-bold border cursor-pointer whitespace-nowrap shrink-0 ${
              placementMode === 'target'
                ? 'bg-[#C85A00] text-white border-[#8C3D00]'
                : 'bg-[#ECECEC] hover:bg-[#E0E0E0] text-[#222222] border-[#999999]'
            }`}
          >
            구조대상
          </button>
          <button
            type="button"
            onClick={() => onPlacementModeChange('goal')}
            className={`px-1.5 py-0.5 text-[10px] font-bold border cursor-pointer whitespace-nowrap shrink-0 ${
              placementMode === 'goal'
                ? 'bg-[#1D7A3A] text-white border-[#125226]'
                : 'bg-[#ECECEC] hover:bg-[#E0E0E0] text-[#222222] border-[#999999]'
            }`}
          >
            목표지점
          </button>
        </div>
      </div>

      <div className="p-2">
        <div className="border border-[#777777] bg-[#FFFFFF]">
          <svg
            viewBox={`0 0 ${SVG_W} ${SVG_H}`}
            className="w-full h-auto block cursor-crosshair"
            onClick={handleSvgClick}
            role="img"
            aria-label="120cm 원형 수조 2D 평면도 — 클릭하여 구조대상 또는 목표지점 배치"
            data-testid="topdown-map-2d"
          >
            <defs>
              <clipPath id="roundPoolClip">
                <circle cx={CX} cy={CY} r={POOL_R_PX - 1} />
              </clipPath>
            </defs>

            {/* Sky-blue outer foldable wall + dark navy inner rim */}
            <circle
              cx={CX}
              cy={CY}
              r={POOL_R_PX + 4}
              fill="#7BB4E9"
              stroke="#4B86BE"
              strokeWidth="1.2"
            />
            <circle
              cx={CX}
              cy={CY}
              r={POOL_R_PX}
              fill="#E4EEF8"
              stroke="#16233A"
              strokeWidth="3.2"
            />

            {/* Clipped interior grid, concentric radius rings, camera footprint & trail */}
            <g clipPath="url(#roundPoolClip)">
              {[0.2, 0.4].map((rM) => (
                <circle
                  key={`ring-${rM}`}
                  cx={CX}
                  cy={CY}
                  r={(rM / TANK_DIMENSIONS.radius) * POOL_R_PX}
                  fill="none"
                  stroke="#BFD0E2"
                  strokeWidth="0.7"
                  strokeDasharray="2 2"
                />
              ))}
              {[-0.4, -0.2, 0, 0.2, 0.4].map((g) => (
                <React.Fragment key={`grid-${g}`}>
                  <line
                    x1={toSvgX(g)}
                    y1={CY - POOL_R_PX}
                    x2={toSvgX(g)}
                    y2={CY + POOL_R_PX}
                    stroke={g === 0 ? '#2CA02C' : '#CBD8E6'}
                    strokeWidth={g === 0 ? 0.9 : 0.6}
                    strokeDasharray={g === 0 ? undefined : '2 2'}
                  />
                  <line
                    x1={CX - POOL_R_PX}
                    y1={toSvgY(g)}
                    x2={CX + POOL_R_PX}
                    y2={toSvgY(g)}
                    stroke={g === 0 ? '#D62728' : '#CBD8E6'}
                    strokeWidth={g === 0 ? 0.9 : 0.6}
                    strokeDasharray={g === 0 ? undefined : '2 2'}
                  />
                </React.Fragment>
              ))}

              <polygon
                points={footprintPoints}
                fill="rgba(43, 87, 154, 0.14)"
                stroke="#2B579A"
                strokeWidth="1.0"
                strokeDasharray="4 2"
              />
              {trailPath && (
                <path d={trailPath} fill="none" stroke="#1F77B4" strokeWidth="1.5" />
              )}

              {/* Inscribed blue centroid diamond & 15x15cm underwater E/W/S/N AprilTags */}
              <polygon
                points={[
                  [0, FLOOR_TAG_CENTROID_RADIUS_M],
                  [FLOOR_TAG_CENTROID_RADIUS_M, 0],
                  [0, -FLOOR_TAG_CENTROID_RADIUS_M],
                  [-FLOOR_TAG_CENTROID_RADIUS_M, 0],
                ]
                  .map(([gx, gy]) => `${toSvgX(gx).toFixed(1)},${toSvgY(gy).toFixed(1)}`)
                  .join(' ')}
                fill="none"
                stroke="#1D4ED8"
                strokeWidth="1.15"
                opacity="0.85"
              />
              {(() => {
                const tagPx = (FLOOR_TAG_OUTER_M / TANK_DIMENSIONS.radius) * POOL_R_PX;
                const halfPx = tagPx / 2;
                return FLOOR_CARDINAL_APRILTAGS.map((tag) => {
                  const tx = toSvgX(tag.x);
                  const ty = toSvgY(tag.y);
                  const detected = liveMode && liveVisibleAnchorIds.includes(tag.id);
                  const strokeCol = detected ? '#059669' : '#1E3A8A';
                  return (
                    <g key={`floor-tag-${tag.id}`} transform={`translate(${tx}, ${ty})`}>
                      <rect
                        x={-halfPx}
                        y={-halfPx}
                        width={tagPx}
                        height={tagPx}
                        fill={detected ? 'rgba(16, 185, 129, 0.20)' : 'rgba(255, 255, 255, 0.85)'}
                        stroke={strokeCol}
                        strokeWidth={detected ? 1.6 : 1.0}
                      />
                      <circle r="2.2" fill="#DC2626" />
                      <text
                        x={tag.x > 0.1 ? halfPx + 2 : tag.x < -0.1 ? -halfPx - 2 : 0}
                        y={tag.y > 0.1 ? -halfPx - 2 : tag.y < -0.1 ? halfPx + 8 : 3}
                        textAnchor={tag.x > 0.1 ? 'start' : tag.x < -0.1 ? 'end' : 'middle'}
                        fontSize="6.5"
                        fontFamily="Malgun Gothic, sans-serif"
                        fontWeight="700"
                        fill={strokeCol}
                      >
                        {tag.shortName}
                      </text>
                    </g>
                  );
                });
              })()}
            </g>

            {mission.phase !== 'MISSION_COMPLETE' && (
              <line
                x1={boatX}
                y1={boatY}
                x2={mission.targetCaptured ? goalX : targetX}
                y2={mission.targetCaptured ? goalY : targetY}
                stroke={mission.targetCaptured ? '#1D7A3A' : '#D95300'}
                strokeWidth="1.2"
                strokeDasharray="3 2"
              />
            )}

            <g transform={`translate(${goalX}, ${goalY})`}>
              <circle
                r="10"
                fill="rgba(44, 160, 44, 0.18)"
                stroke="#1D7A3A"
                strokeWidth="1.4"
                strokeDasharray="3 2"
              />
              <circle r="2.2" fill="#1D7A3A" />
              <text
                x="0"
                y="-12"
                textAnchor="middle"
                fontSize="8"
                fontFamily="Malgun Gothic, sans-serif"
                fontWeight="700"
                fill="#145A2B"
              >
                목표
              </text>
            </g>

            {!mission.targetCaptured && (
              <g transform={`translate(${targetX}, ${targetY})`}>
                <circle r="5.5" fill="#F97316" stroke="#9A3412" strokeWidth="1.2" />
                <text
                  x="0"
                  y="-9"
                  textAnchor="middle"
                  fontSize="8"
                  fontFamily="Malgun Gothic, sans-serif"
                  fontWeight="700"
                  fill="#B84400"
                >
                  구조대상
                </text>
              </g>
            )}

            <line
              x1={camX}
              y1={camY}
              x2={activeCalTag ? toSvgX(activeCalTag.x) : boatX}
              y2={activeCalTag ? toSvgY(activeCalTag.y) : boatY}
              stroke={activeCalTag ? '#D97706' : aruco.detected ? '#1D7A3A' : '#CC0000'}
              strokeWidth={activeCalTag ? 1.3 : 0.9}
              strokeDasharray="3 2"
            />

            {!liveMode && CORNER_APRILTAGS.map((tag, idx) => {
              const tx = toSvgX(tag.x);
              const ty = toSvgY(tag.y);
              const isScanning =
                calibration.mode === 'CALIBRATING' && calibration.activeTagIndex === idx;
              const isCalibrated = calibration.calibratedTagIds.includes(tag.id);
              const strokeCol = isScanning ? '#D97706' : isCalibrated ? '#1D7A3A' : '#2B579A';
              return (
                <g key={`tag-${tag.id}`} transform={`translate(${tx}, ${ty})`}>
                  <rect
                    x="-4.5"
                    y="-4.5"
                    width="9"
                    height="9"
                    fill="#FFFFFF"
                    stroke={strokeCol}
                    strokeWidth={isScanning ? 1.8 : 1.2}
                  />
                  <rect x="-2" y="-2" width="4" height="4" fill="#111111" />
                  <text
                    x={tag.x < 0 ? -7 : 7}
                    y="3"
                    textAnchor={tag.x < 0 ? 'end' : 'start'}
                    fontSize="7"
                    fontFamily="Consolas, monospace"
                    fontWeight="700"
                    fill={strokeCol}
                  >
                    AT{tag.id}
                  </text>
                </g>
              );
            })}

            <g transform={`translate(${boatX}, ${boatY}) rotate(${-pose.yawDeg})`}>
              <polygon points="10,0 -7,-4.5 -7,4.5" fill="#111111" stroke="#FFFFFF" strokeWidth="1" />
              {mission.targetCaptured && (
                <circle cx="12" cy="0" r="2.8" fill="#FF7F0E" stroke="#FFFFFF" strokeWidth="1" />
              )}
              <line
                x1="-7"
                y1="0"
                x2={-7 - Math.cos((pose.rudderDeg * Math.PI) / 180) * 5}
                y2={Math.sin((pose.rudderDeg * Math.PI) / 180) * 5}
                stroke="#D95300"
                strokeWidth="2"
              />
            </g>

            <g transform={`translate(${camX}, ${camY})`}>
              <rect x="-5" y="-5" width="10" height="10" fill="#2B579A" stroke="#FFFFFF" strokeWidth="1" />
              <text
                x="7"
                y="3"
                fontSize="7.5"
                fontFamily="Consolas, monospace"
                fontWeight="700"
                fill="#2B579A"
              >
                PTZ
              </text>
            </g>

            {/* Axis & diameter scale markings */}
            <text
              x={CX + POOL_R_PX + 9}
              y={CY + 3}
              textAnchor="start"
              fontSize="8"
              fontFamily="Consolas, monospace"
              fill="#CC0000"
              fontWeight="700"
            >
              +0.6m
            </text>
            <text
              x={CX - POOL_R_PX - 9}
              y={CY + 3}
              textAnchor="end"
              fontSize="8"
              fontFamily="Consolas, monospace"
              fill="#444444"
            >
              -0.6m
            </text>
            <text
              x={CX}
              y={CY - POOL_R_PX - 7}
              textAnchor="middle"
              fontSize="8"
              fontFamily="Consolas, monospace"
              fill="#1D7A3A"
              fontWeight="700"
            >
              +Y(+0.6m)
            </text>
            <text
              x={CX}
              y={CY + POOL_R_PX + 14}
              textAnchor="middle"
              fontSize="8"
              fontFamily="Consolas, monospace"
              fill="#444444"
            >
              -0.6m (Ø120cm)
            </text>
          </svg>
        </div>

        <div className="mt-1.5 grid grid-cols-2 border border-[#BBBBBB] bg-[#FFFFFF] divide-x divide-[#CCCCCC] text-[11px] font-mono tabular-nums">
          <div className="px-2 py-0.5 flex items-center justify-between">
            <span className="font-sans text-[10.5px] text-[#555555]">구조대상</span>
            <strong className="text-[#C85A00]">
              {mission.targetCaptured ? '포획됨' : `${distTarget.toFixed(2)}m`}
            </strong>
          </div>
          <div className="px-2 py-0.5 flex items-center justify-between">
            <span className="font-sans text-[10.5px] text-[#555555]">목표지점</span>
            <strong className="text-[#1D7A3A]">{distGoal.toFixed(2)}m</strong>
          </div>
        </div>
      </div>
    </section>
  );
};
