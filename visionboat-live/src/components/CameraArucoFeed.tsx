import React, { useMemo, useState } from 'react';
import {
  CAMERA_RES_H,
  CAMERA_RES_W,
  TANK_DIMENSIONS,
  getCameraBasis,
  projectGlobalToCamera,
  toArduinoServoAngles,
} from '../simulation/kinematics';
import type {
  ArucoDetectionResult,
  CalibrationState,
  CameraRigState,
  MissionEntities,
} from '../types/telemetry';

interface CameraArucoFeedProps {
  cameraRig: CameraRigState;
  aruco: ArucoDetectionResult;
  calibration: CalibrationState;
  mission: MissionEntities;
  liveMode?: boolean;
}

const VIEW_W = 320;
const VIEW_H = 180;

export const CameraArucoFeed: React.FC<CameraArucoFeedProps> = ({
  cameraRig,
  aruco,
  calibration,
  mission,
  liveMode = false,
}) => {
  const [liveImgError, setLiveImgError] = useState(false);
  const servo = toArduinoServoAngles(cameraRig);

  const projectedGridLines = useMemo(() => {
    const cam = getCameraBasis(cameraRig);
    const lines: Array<{ x1: number; y1: number; x2: number; y2: number; major: boolean }> = [];
    const r = TANK_DIMENSIONS.radius;

    const addSegment = (
      ax: number,
      ay: number,
      az: number,
      bx: number,
      by: number,
      bz: number,
      major: boolean
    ) => {
      const p0 = projectGlobalToCamera({ x: ax, y: ay, z: az }, cam);
      const p1 = projectGlobalToCamera({ x: bx, y: by, z: bz }, cam);
      if (p0.inFront && p1.inFront) {
        lines.push({
          x1: p0.u * VIEW_W,
          y1: p0.v * VIEW_H,
          x2: p1.u * VIEW_W,
          y2: p1.v * VIEW_H,
          major,
        });
      }
    };

    // Circular pool top rim (z = freeboardZ) & waterline ring (z = 0) + inner 0.3m ring
    const ringSegs = 36;
    for (let i = 0; i < ringSegs; i++) {
      const a0 = (i / ringSegs) * Math.PI * 2;
      const a1 = ((i + 1) / ringSegs) * Math.PI * 2;
      addSegment(
        Math.cos(a0) * r,
        Math.sin(a0) * r,
        TANK_DIMENSIONS.freeboardZ,
        Math.cos(a1) * r,
        Math.sin(a1) * r,
        TANK_DIMENSIONS.freeboardZ,
        true
      );
      addSegment(
        Math.cos(a0) * r,
        Math.sin(a0) * r,
        0,
        Math.cos(a1) * r,
        Math.sin(a1) * r,
        0,
        false
      );
      addSegment(
        Math.cos(a0) * (r * 0.5),
        Math.sin(a0) * (r * 0.5),
        0,
        Math.cos(a1) * (r * 0.5),
        Math.sin(a1) * (r * 0.5),
        0,
        false
      );
    }

    // Center X and Y axes across the circular waterline
    const axisSteps = 6;
    for (let i = 0; i < axisSteps; i++) {
      const t0 = -r + (i / axisSteps) * (2 * r);
      const t1 = -r + ((i + 1) / axisSteps) * (2 * r);
      addSegment(t0, 0, 0, t1, 0, 0, true);
      addSegment(0, t0, 0, 0, t1, 0, true);
    }

    return lines;
  }, [cameraRig]);

  const statusMeta =
    aruco.visibilityStatus === 'LOCKED'
      ? { label: '● 인식 잠금', cls: 'text-emerald-700' }
      : aruco.visibilityStatus === 'PARTIAL'
      ? { label: '▲ 부분 인식', cls: 'text-amber-700' }
      : { label: '✖ 시야 이탈', cls: 'text-rose-700' };

  const allCornersInFront = aruco.cornersUV.every((c) => c.inFront);
  const markerPolygonPoints = allCornersInFront
    ? aruco.cornersUV
        .map((c) => `${(c.u * VIEW_W).toFixed(1)},${(c.v * VIEW_H).toFixed(1)}`)
        .join(' ')
    : '';

  const innerMarkerPolygonPoints = allCornersInFront
    ? aruco.cornersUV
        .map((c) => {
          const cx = aruco.centerUV.u;
          const cy = aruco.centerUV.v;
          const iu = cx + (c.u - cx) * 0.68;
          const iv = cy + (c.v - cy) * 0.68;
          return `${(iu * VIEW_W).toFixed(1)},${(iv * VIEW_H).toFixed(1)}`;
        })
        .join(' ')
    : '';

  const boatInFront = aruco.boatOutlineUV.every((p) => p.inFront);
  const boatPolygonPoints = boatInFront
    ? aruco.boatOutlineUV
        .map((p) => `${(p.u * VIEW_W).toFixed(1)},${(p.v * VIEW_H).toFixed(1)}`)
        .join(' ')
    : '';

  const boxStroke =
    aruco.visibilityStatus === 'LOCKED'
      ? '#10B981'
      : aruco.visibilityStatus === 'PARTIAL'
      ? '#F59E0B'
      : '#EF4444';

  const isInFrame = (u: number, v: number) => u >= -0.05 && u <= 1.05 && v >= -0.05 && v <= 1.05;

  const isCalibrating = calibration.mode === 'CALIBRATING';
  const headerBadge = isCalibrating
    ? {
        label: `● AT#${calibration.activeTagIndex} 재보정 (${calibration.calibratedTagIds.length}/4)`,
        cls: 'text-amber-700',
      }
    : statusMeta;

  return (
    <section className="bg-[#F6F6F6] border border-[#999999]">
      <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex items-center justify-between gap-2">
        <h2 className="text-xs font-bold text-[#111111]">
          {liveMode ? '실시간 카메라 스트림 (AprilTag 25h9)' : `카메라 화면 (OpenCV / ArUco #${aruco.markerId})`}
        </h2>
        <span
          className={`text-[11px] font-bold whitespace-nowrap shrink-0 ${liveMode ? 'text-emerald-700' : headerBadge.cls}`}
          data-testid="aruco-status-label"
        >
          {liveMode ? (liveImgError ? '✖ 스트림 대기' : '● LIVE MJPEG') : headerBadge.label}
        </span>
      </div>

      <div className="p-2">
        <div className="relative w-full aspect-video overflow-hidden border border-[#555555] bg-[#11161A]">
          {liveMode ? (
            !liveImgError ? (
              <img
                src="/camera/stream"
                alt="실시간 USB 카메라 스트림"
                onError={() => setLiveImgError(true)}
                className="w-full h-full object-contain bg-[#11161A]"
              />
            ) : (
              <div className="w-full h-full flex flex-col items-center justify-center text-xs text-slate-300 gap-2">
                <span>카메라 스트림 연결 대기 중...</span>
                <button
                  type="button"
                  onClick={() => setLiveImgError(false)}
                  className="px-2 py-1 text-[11px] bg-teal-700 text-white rounded cursor-pointer"
                >
                  다시 시도
                </button>
              </div>
            )
          ) : (
          <svg
            viewBox={`0 0 ${VIEW_W} ${VIEW_H}`}
            className="w-full h-full block"
            role="img"
            aria-label="아두이노 팬틸트 카메라 ArUco 및 구조대상 인식 영상"
          >
            <rect width={VIEW_W} height={VIEW_H} fill="#141C21" />

            <g>
              {projectedGridLines.map((ln, idx) => (
                <line
                  key={idx}
                  x1={ln.x1}
                  y1={ln.y1}
                  x2={ln.x2}
                  y2={ln.y2}
                  stroke={ln.major ? 'rgba(0, 220, 120, 0.35)' : 'rgba(0, 220, 120, 0.14)'}
                  strokeWidth={ln.major ? 1.0 : 0.6}
                />
              ))}
            </g>

            {aruco.aprilTagsUV.map((tag) => {
              if (!tag.inView || !tag.cornersUV.every((c) => c.inFront)) return null;
              const pts = tag.cornersUV
                .map((c) => `${(c.u * VIEW_W).toFixed(1)},${(c.v * VIEW_H).toFixed(1)}`)
                .join(' ');
              const strokeCol = tag.scanning
                ? '#FFD000'
                : tag.calibrated
                ? '#00FF66'
                : '#38BDF8';
              return (
                <g key={`at-${tag.id}`}>
                  <polygon
                    points={pts}
                    fill="#FFFFFF"
                    fillOpacity="0.9"
                    stroke={strokeCol}
                    strokeWidth={tag.scanning ? 2.2 : 1.4}
                  />
                  <text
                    x={tag.centerUV.u * VIEW_W + 7}
                    y={tag.centerUV.v * VIEW_H - 6}
                    fill={strokeCol}
                    fontSize="8.5"
                    fontFamily="Consolas, monospace"
                    fontWeight="700"
                  >
                    AT#{tag.id}
                  </text>
                </g>
              );
            })}

            {aruco.goalPointUV.inFront && isInFrame(aruco.goalPointUV.u, aruco.goalPointUV.v) && (
              <g
                transform={`translate(${aruco.goalPointUV.u * VIEW_W}, ${aruco.goalPointUV.v * VIEW_H})`}
              >
                <ellipse
                  rx="13"
                  ry="8"
                  fill="rgba(0, 255, 100, 0.16)"
                  stroke="#00FF66"
                  strokeWidth="1.4"
                  strokeDasharray="3 2"
                />
                <text
                  x="15"
                  y="3"
                  fill="#00FF66"
                  fontSize="8.5"
                  fontFamily="Malgun Gothic, sans-serif"
                  fontWeight="700"
                >
                  목표지점
                </text>
              </g>
            )}

            {aruco.rescueTargetUV.inFront &&
              isInFrame(aruco.rescueTargetUV.u, aruco.rescueTargetUV.v) && (
                <g
                  transform={`translate(${aruco.rescueTargetUV.u * VIEW_W}, ${aruco.rescueTargetUV.v * VIEW_H})`}
                >
                  <circle
                    r="5.5"
                    fill="#FF7F0E"
                    stroke="#FFFFFF"
                    strokeWidth="1.2"
                  />
                  <text
                    x={mission.targetCaptured ? -34 : 9}
                    y={mission.targetCaptured ? 13 : -6}
                    fill="#FFCC66"
                    fontSize="8.5"
                    fontFamily="Malgun Gothic, sans-serif"
                    fontWeight="700"
                  >
                    {mission.targetCaptured ? '구조중' : '구조대상'}
                  </text>
                </g>
              )}

            {boatInFront && (
              <polygon
                points={boatPolygonPoints}
                fill="rgba(255, 255, 255, 0.2)"
                stroke="rgba(255, 255, 255, 0.8)"
                strokeWidth="1.2"
              />
            )}

            {allCornersInFront && (
              <g>
                <polygon
                  points={markerPolygonPoints}
                  fill="#FFFFFF"
                  fillOpacity={aruco.detected ? 0.95 : 0.45}
                  stroke={boxStroke}
                  strokeWidth="2"
                />
                <polygon
                  points={innerMarkerPolygonPoints}
                  fill="#000000"
                  fillOpacity={aruco.detected ? 0.92 : 0.45}
                />
                {aruco.cornersUV.map((c, idx) => (
                  <circle
                    key={idx}
                    cx={c.u * VIEW_W}
                    cy={c.v * VIEW_H}
                    r="2.3"
                    fill={idx === 0 ? '#FF0000' : '#00FF00'}
                  />
                ))}

                {aruco.detected && aruco.axesUV.origin.inFront && (
                  <g strokeWidth="1.8">
                    {aruco.axesUV.xEnd.inFront && (
                      <line
                        x1={aruco.axesUV.origin.u * VIEW_W}
                        y1={aruco.axesUV.origin.v * VIEW_H}
                        x2={aruco.axesUV.xEnd.u * VIEW_W}
                        y2={aruco.axesUV.xEnd.v * VIEW_H}
                        stroke="#FF3333"
                      />
                    )}
                    {aruco.axesUV.yEnd.inFront && (
                      <line
                        x1={aruco.axesUV.origin.u * VIEW_W}
                        y1={aruco.axesUV.origin.v * VIEW_H}
                        x2={aruco.axesUV.yEnd.u * VIEW_W}
                        y2={aruco.axesUV.yEnd.v * VIEW_H}
                        stroke="#00FF00"
                      />
                    )}
                    {aruco.axesUV.zEnd.inFront && (
                      <line
                        x1={aruco.axesUV.origin.u * VIEW_W}
                        y1={aruco.axesUV.origin.v * VIEW_H}
                        x2={aruco.axesUV.zEnd.u * VIEW_W}
                        y2={aruco.axesUV.zEnd.v * VIEW_H}
                        stroke="#3399FF"
                      />
                    )}
                  </g>
                )}

                {aruco.centerUV.inFront && (
                  <text
                    x={aruco.centerUV.u * VIEW_W + 8}
                    y={aruco.centerUV.v * VIEW_H - 8}
                    fill="#00FF00"
                    fontSize="9"
                    fontFamily="Consolas, monospace"
                    fontWeight="700"
                  >
                    ID:{aruco.markerId}
                  </text>
                )}
              </g>
            )}

            <g stroke="rgba(0,255,0,0.45)" strokeWidth="0.9">
              <line x1={VIEW_W / 2 - 10} y1={VIEW_H / 2} x2={VIEW_W / 2 + 10} y2={VIEW_H / 2} />
              <line x1={VIEW_W / 2} y1={VIEW_H / 2 - 10} x2={VIEW_W / 2} y2={VIEW_H / 2 + 10} />
            </g>

            {!isCalibrating && aruco.visibilityStatus === 'OUT_OF_VIEW' && (
              <g>
                <rect
                  x={VIEW_W / 2 - 74}
                  y={VIEW_H / 2 - 14}
                  width="148"
                  height="28"
                  fill="rgba(0, 0, 0, 0.85)"
                  stroke="#FF4444"
                  strokeWidth="1"
                />
                <text
                  x={VIEW_W / 2}
                  y={VIEW_H / 2 + 3}
                  textAnchor="middle"
                  fill="#FF6666"
                  fontSize="10"
                  fontFamily="Malgun Gothic, sans-serif"
                  fontWeight="700"
                >
                  마커 #12 인식 실패
                </text>
              </g>
            )}
          </svg>
          )}

          {!liveMode && (
            <>
              <div className="absolute top-1 left-1.5 text-[10px] font-mono tabular-nums text-[#00FF66] pointer-events-none">
                {CAMERA_RES_W}x{CAMERA_RES_H} FOV:{cameraRig.hfovDeg.toFixed(0)}
              </div>
              <div className="absolute top-1 right-1.5 text-[10px] font-mono tabular-nums text-[#FFFF00] pointer-events-none">
                P:{servo.panServoDeg.toFixed(0)} T:{servo.tiltServoDeg.toFixed(0)}
              </div>
            </>
          )}
        </div>

        <div className="mt-1.5 grid grid-cols-3 border border-[#BBBBBB] bg-[#FFFFFF] text-[11px] divide-x divide-[#CCCCCC]">
          <div className="px-1.5 py-1">
            <div className="text-[10px] text-[#555555]">픽셀(u,v)</div>
            <div className="font-mono tabular-nums font-bold text-[#111111]">
              {aruco.detected
                ? `${Math.round(aruco.pixelX)},${Math.round(aruco.pixelY)}`
                : isCalibrating
                ? `AT#${calibration.activeTagIndex}`
                : '---'}
            </div>
          </div>
          <div className="px-1.5 py-1">
            <div className="text-[10px] text-[#555555]">거리</div>
            <div className="font-mono tabular-nums font-bold text-[#111111]">
              {aruco.distanceM.toFixed(2)}m
            </div>
          </div>
          <div className="px-1.5 py-1">
            <div className="text-[10px] text-[#555555]">좌표 드리프트</div>
            <div
              className={`font-mono tabular-nums font-bold ${
                calibration.driftMm > 18 ? 'text-[#B45309]' : 'text-[#007700]'
              }`}
            >
              {calibration.driftMm.toFixed(1)}mm
            </div>
          </div>
        </div>
      </div>
    </section>
  );
};
