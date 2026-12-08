import React from 'react';
import { globalPanFromServoDeg, toArduinoServoAngles } from '../simulation/kinematics';
import type {
  BoatActuators,
  BoatPose,
  CalibrationState,
  CameraRigState,
  DisplayLayers,
  MissionEntities,
  TrajectoryPreset,
} from '../types/telemetry';

interface ControlSidebarProps {
  preset: TrajectoryPreset;
  onPresetChange: (preset: TrajectoryPreset) => void;
  pose: BoatPose;
  manualActuators: BoatActuators;
  onManualActuatorsChange: (patch: Partial<BoatActuators>) => void;
  mission: MissionEntities;
  cameraRig: CameraRigState;
  onCameraRigChange: (patch: Partial<CameraRigState>) => void;
  calibration: CalibrationState;
  onTriggerCalibration: () => void;
  onToggleAutoRecalibrate: (enabled: boolean) => void;
  layers: DisplayLayers;
  onLayersChange: (patch: Partial<DisplayLayers>) => void;
  onResetAll: () => void;
}

const PRESET_OPTIONS: Array<{ id: TrajectoryPreset; label: string }> = [
  { id: 'rescue', label: '구조 임무' },
  { id: 'figure8', label: '8자 주행' },
  { id: 'circle', label: '원형 주행' },
  { id: 'manual', label: '수동 조종' },
];

export const ControlSidebar: React.FC<ControlSidebarProps> = ({
  preset,
  onPresetChange,
  pose,
  manualActuators,
  onManualActuatorsChange,
  mission,
  cameraRig,
  onCameraRigChange,
  calibration,
  onTriggerCalibration,
  onToggleAutoRecalibrate,
  layers,
  onLayersChange,
  onResetAll,
}) => {
  const servo = toArduinoServoAngles(cameraRig);
  const shownThrottle = preset === 'manual' ? manualActuators.throttle : pose.throttle;
  const shownRudder = preset === 'manual' ? manualActuators.rudderDeg : pose.rudderDeg;

  const phaseLabel =
    mission.phase === 'APPROACH_TARGET'
      ? '[진행] 1단계: 구조대상 접근중'
      : mission.phase === 'DELIVER_TO_GOAL'
      ? '[진행] 2단계: 목표지점 이송중'
      : '[완료] 3단계: 목표지점 도착';

  return (
    <aside
      className="w-full xl:w-[286px] shrink-0 flex flex-col gap-2"
      aria-label="보트 구동계 및 아두이노 팬틸트 제어 패널"
    >
      {/* 1. Mission & Driving Mode */}
      <div className="bg-[#F6F6F6] border border-[#999999]">
        <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex items-center justify-between">
          <h2 className="text-xs font-bold text-[#111111]">1. 주행 모드</h2>
          <button
            type="button"
            onClick={onResetAll}
            className="px-2 py-0.5 text-[11px] bg-[#EFEFEF] hover:bg-[#E0E0E0] border border-[#888888] text-[#111111] cursor-pointer"
            title="보트 및 구조 임무 초기화"
          >
            초기화
          </button>
        </div>

        <div className="p-2.5">
          <div className="grid grid-cols-2 gap-1">
            {PRESET_OPTIONS.map((opt) => {
              const active = preset === opt.id;
              return (
                <button
                  key={opt.id}
                  type="button"
                  onClick={() => onPresetChange(opt.id)}
                  className={`px-2 py-1 text-xs border whitespace-nowrap shrink-0 cursor-pointer ${
                    active
                      ? 'bg-[#2B579A] text-white border-[#1B3A6B] font-bold'
                      : 'bg-[#EBEBEB] text-[#222222] border-[#999999] hover:bg-[#DFDFDF]'
                  }`}
                >
                  {opt.label}
                </button>
              );
            })}
          </div>

          <div className="mt-2 px-2 py-1 bg-[#FFFFFF] border border-[#C0C0C0] text-[11px] font-mono text-[#B45309]">
            {phaseLabel}
          </div>
        </div>
      </div>

      {/* 2. Single Motor + Single Rudder Actuator Controls */}
      <div className="bg-[#F6F6F6] border border-[#999999]">
        <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex items-center justify-between">
          <h2 className="text-xs font-bold text-[#111111]">2. 모터 / 조향기</h2>
          <span className="text-[11px] font-mono tabular-nums text-[#333333]">
            v={pose.surgeSpeed.toFixed(2)}m/s
          </span>
        </div>

        <div className="p-2.5 space-y-2.5">
          <div>
            <div className="flex items-center justify-between text-xs mb-0.5">
              <label htmlFor="slider-motor-throttle" className="text-[#222222]">
                추진 모터 출력
              </label>
              <div className="flex items-center gap-1.5">
                <span className="font-mono tabular-nums text-[#111111] font-bold">
                  {Math.round(shownThrottle * 100)}%
                </span>
                <button
                  type="button"
                  onClick={() => onManualActuatorsChange({ throttle: 0 })}
                  className="px-1.5 py-0 text-[10px] bg-[#EAEAEA] border border-[#999999] text-[#222222] hover:bg-[#DADADA] cursor-pointer"
                >
                  정지
                </button>
              </div>
            </div>
            <input
              id="slider-motor-throttle"
              type="range"
              min={-0.35}
              max={1.0}
              step={0.05}
              value={Number(shownThrottle.toFixed(2))}
              onChange={(e) =>
                onManualActuatorsChange({ throttle: parseFloat(e.target.value) })
              }
              className="w-full lab-slider"
            />
          </div>

          <div>
            <div className="flex items-center justify-between text-xs mb-0.5">
              <label htmlFor="slider-rudder-deg" className="text-[#222222]">
                방향타 각도 (Rudder)
              </label>
              <div className="flex items-center gap-1.5">
                <span className="font-mono tabular-nums text-[#111111] font-bold">
                  {shownRudder >= 0 ? '+' : ''}
                  {shownRudder.toFixed(0)}°
                </span>
                <button
                  type="button"
                  onClick={() => onManualActuatorsChange({ rudderDeg: 0 })}
                  className="px-1.5 py-0 text-[10px] bg-[#EAEAEA] border border-[#999999] text-[#222222] hover:bg-[#DADADA] cursor-pointer"
                >
                  중립
                </button>
              </div>
            </div>
            <input
              id="slider-rudder-deg"
              type="range"
              min={-35}
              max={35}
              step={1}
              value={Math.round(shownRudder)}
              onChange={(e) =>
                onManualActuatorsChange({ rudderDeg: parseFloat(e.target.value) })
              }
              className="w-full lab-slider"
            />
            <p className="mt-0.5 text-[11px] text-[#555555] leading-tight">
              ※ 정지시 제자리 회전 불가 (키보드: W/S, A/D)
            </p>
          </div>
        </div>
      </div>

      {/* 3. Single Arduino Pan-Tilt Servo & 4-Corner AprilTag Calibration */}
      <div className="bg-[#F6F6F6] border border-[#999999]">
        <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1 flex items-center justify-between gap-2">
          <h2 className="text-xs font-bold text-[#111111]">3. 팬틸트 / 좌표 보정</h2>
          <label className="inline-flex items-center gap-1 text-[11px] text-[#111111] cursor-pointer">
            <input
              type="checkbox"
              checked={cameraRig.autoTrack}
              onChange={(e) => onCameraRigChange({ autoTrack: e.target.checked })}
              className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
            />
            <span>자동추적</span>
          </label>
        </div>

        <div className="p-2.5 space-y-2">
          <div className="bg-[#FFFFFF] border border-[#BDBDBD] p-2 space-y-1.5">
            <div className="flex items-center justify-between text-[11px]">
              <span className="font-mono text-[#222222]">
                {calibration.mode === 'CALIBRATING'
                  ? `AT#${calibration.activeTagIndex} 스캔 (${calibration.calibratedTagIds.length}/4)`
                  : `드리프트: ${calibration.driftMm.toFixed(1)}mm`}
              </span>
              <label className="inline-flex items-center gap-1 text-[#333333] cursor-pointer">
                <input
                  type="checkbox"
                  checked={calibration.autoRecalibrate}
                  onChange={(e) => onToggleAutoRecalibrate(e.target.checked)}
                  className="w-3 h-3 accent-[#2B579A] cursor-pointer"
                />
                <span>주기보정</span>
              </label>
            </div>
            <button
              type="button"
              onClick={onTriggerCalibration}
              disabled={calibration.mode === 'CALIBRATING'}
              className={`w-full px-2 py-1 text-xs font-bold border cursor-pointer ${
                calibration.mode === 'CALIBRATING'
                  ? 'bg-[#FFF3CD] text-[#856404] border-[#C9A63B] cursor-wait'
                  : 'bg-[#2B579A] text-white border-[#1B3A6B] hover:bg-[#1E3F73]'
              }`}
            >
              {calibration.mode === 'CALIBRATING'
                ? '4모서리 AprilTag 재보정 중...'
                : 'AprilTag 글로벌 좌표 재보정'}
            </button>
          </div>

          <div>
            <div className="flex justify-between text-xs mb-0.5">
              <label htmlFor="slider-cam-pan" className="text-[#222222]">
                Pan 서보 (PWM)
              </label>
              <span className="font-mono tabular-nums text-[#111111]">
                {servo.panServoDeg.toFixed(0)}°
              </span>
            </div>
            <input
              id="slider-cam-pan"
              type="range"
              min={0}
              max={180}
              step={1}
              value={Math.round(servo.panServoDeg)}
              onChange={(e) =>
                onCameraRigChange({
                  autoTrack: false,
                  panDeg: globalPanFromServoDeg(cameraRig, parseFloat(e.target.value)),
                })
              }
              className="w-full lab-slider"
            />
          </div>

          <div>
            <div className="flex justify-between text-xs mb-0.5">
              <label htmlFor="slider-cam-tilt" className="text-[#222222]">
                Tilt 서보 (PWM)
              </label>
              <span className="font-mono tabular-nums text-[#111111]">
                {servo.tiltServoDeg.toFixed(0)}° ({cameraRig.tiltDeg.toFixed(0)}°)
              </span>
            </div>
            <input
              id="slider-cam-tilt"
              type="range"
              min={-75}
              max={-10}
              step={1}
              value={Math.round(cameraRig.tiltDeg)}
              onChange={(e) =>
                onCameraRigChange({
                  autoTrack: false,
                  tiltDeg: parseFloat(e.target.value),
                })
              }
              className="w-full lab-slider"
            />
          </div>

          <div>
            <div className="flex justify-between text-xs mb-0.5">
              <label htmlFor="slider-cam-fov" className="text-[#222222]">
                카메라 시야각 (HFOV)
              </label>
              <span className="font-mono tabular-nums text-[#111111]">
                {cameraRig.hfovDeg.toFixed(0)}°
              </span>
            </div>
            <input
              id="slider-cam-fov"
              type="range"
              min={35}
              max={90}
              step={1}
              value={Math.round(cameraRig.hfovDeg)}
              onChange={(e) =>
                onCameraRigChange({ hfovDeg: parseFloat(e.target.value) })
              }
              className="w-full lab-slider"
            />
          </div>
        </div>
      </div>

      {/* 4. 3D Display Layers */}
      <div className="bg-[#F6F6F6] border border-[#999999]">
        <div className="bg-[#DCDCDC] border-b border-[#ADADAD] px-2.5 py-1">
          <h2 className="text-xs font-bold text-[#111111]">4. 3D 표시 옵션</h2>
        </div>
        <div className="p-2.5 grid grid-cols-2 gap-1.5 text-xs text-[#222222]">
          <label className="inline-flex items-center gap-1.5 cursor-pointer">
            <input
              type="checkbox"
              checked={layers.showFrustum}
              onChange={(e) => onLayersChange({ showFrustum: e.target.checked })}
              className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
            />
            <span>시야각(FOV)</span>
          </label>
          <label className="inline-flex items-center gap-1.5 cursor-pointer">
            <input
              type="checkbox"
              checked={layers.showOpticalRay}
              onChange={(e) => onLayersChange({ showOpticalRay: e.target.checked })}
              className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
            />
            <span>광학 추적선</span>
          </label>
          <label className="inline-flex items-center gap-1.5 cursor-pointer">
            <input
              type="checkbox"
              checked={layers.showTrail}
              onChange={(e) => onLayersChange({ showTrail: e.target.checked })}
              className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
            />
            <span>이동 경로</span>
          </label>
          <label className="inline-flex items-center gap-1.5 cursor-pointer">
            <input
              type="checkbox"
              checked={layers.showLocalAxes}
              onChange={(e) => onLayersChange({ showLocalAxes: e.target.checked })}
              className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
            />
            <span>로컬 좌표축</span>
          </label>
        </div>
      </div>
    </aside>
  );
};
