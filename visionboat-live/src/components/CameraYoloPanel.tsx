import { useEffect, useState } from 'react';
import { Camera, Circle, Compass, Crosshair, FolderOpen, Lock, RefreshCw, RotateCcw, Square, Tag, Unlock, Video } from 'lucide-react';
import { patchSharedCameraStatus, useSharedCameraStatus } from '../api/liveFeedStore';

type CameraModelOption = { key: string; label: string };
type CameraDeviceOption = { id: number; kind?: string; label: string; name?: string };
type CameraDetection = { label: string; conf: number };
type CameraPoseMetric = { x_m: number; y_m: number; z_m: number; pan_deg: number; tilt_deg: number };
type CalibrationInfo = {
  calibrated: boolean;
  locked?: boolean;
  map_frozen?: boolean;
  update_mode?: string;
  servo_model_ready?: boolean;
  servo_model_rms_deg?: number | null;
  frozen_rms_px?: number | null;
  mount_fixed?: boolean;
  learned_anchors?: number[];
  learned_anchor_xy?: Record<string, [number, number]>;
  anchor_tags: number[];
  anchor_count: number;
  visible_anchor_tags?: number[];
  missing_anchor_tags?: number[];
  placement_status?: 'ok' | 'partial' | 'error';
  reproj_px: number | null;
  age_s: number | null;
  interval_s: number;
  count: number;
  cam_xyz: [number, number, number] | null;
  camera_pose?: CameraPoseMetric | null;
};
type BoatPoseMetric = { x_m: number; y_m: number; yaw_deg: number };
type TargetPoseMetric = { x_m: number; y_m: number };
type RecordingInfo = {
  active: boolean;
  session_id: string | null;
  session_dir: string | null;
  frames_saved: number;
  frames_detected: number;
  dropped: number;
  target_fps: number | null;
  last_session_dir?: string | null;
  error?: string | null;
};
type TrackingInfo = {
  enabled: boolean;
  patrol_enabled?: boolean;
  scan_once_enabled?: boolean;
  scan_once_progress?: string;
  patrol_sector?: string | null;
  patrol_waypoint_index?: number;
  patrol_waypoint_count?: number;
  hold_only?: boolean;
  target_id: number;
  state: 'off' | 'searching' | 'locked' | 'patrolling' | string;
  locked: boolean;
  connected: boolean;
  pantilt_mode?: string | null;
  pan_deg: number;
  tilt_deg: number;
  limits?: { pan_min_deg: number; pan_max_deg: number; tilt_min_deg: number; tilt_max_deg: number };
  target_px?: [number, number] | null;
  error_px?: [number, number] | null;
  error_norm?: [number, number] | null;
  invert_pan: boolean;
  invert_tilt: boolean;
  swap_axes?: boolean;
  speed?: 'slow' | 'normal' | 'fast';
  commands_sent: number;
  error?: string | null;
};
type WorldMapAnchor = {
  id: number;
  label: string;
  visible: boolean;
  mapped: boolean;
  age_s: number | null;
  seen_count: number;
  world_xy_m: [number, number] | null;
};
type WorldMapEntity = {
  x_m: number;
  y_m: number;
  yaw_deg?: number;
  vx_mps: number;
  vy_mps: number;
  ax_mps2: number;
  ay_mps2: number;
  speed_mps: number;
  yaw_rate_dps?: number;
  yaw_accel_dps2?: number;
  observed: boolean;
  source: 'observed' | 'predicted';
  age_s: number;
  obs_count: number;
  det_conf?: number | null;
};
type WorldMapInfo = {
  tank_radius_m: number;
  map_frozen?: boolean;
  static_map_rms_px?: number | null;
  mapped_anchors: number[];
  coverage_pct: number;
  anchors: Record<string, WorldMapAnchor>;
  boat: WorldMapEntity | null;
  target: WorldMapEntity | null;
};
type MapScanInfo = {
  state: 'idle' | 'scanning' | 'collecting' | 'frozen' | 'error' | string;
  frame_count: number;
  covisible_frames: number;
  seen_tag_ids: number[];
  co_visible_edges: [number, number][];
  isolated_registered_ids?: number[];
  pair_distances_m?: Record<string, number>;
  live_pair_distances_m?: Record<string, number>;
  relocation_detected?: boolean;
  loaded_from_disk?: boolean;
  saved_path?: string | null;
  rms_px: number | null;
  servo_rms_deg: number | null;
  error: string | null;
};
type CameraStatus = {
  running: boolean;
  camera: number;
  resolution: [number, number];
  fps: number;
  family: string;
  model: string;
  model_loading?: boolean;
  conf: number;
  rotate_deg?: number;
  available_models: CameraModelOption[];
  available_cameras?: CameraDeviceOption[];
  tags: number[];
  detections: CameraDetection[];
  calibration?: CalibrationInfo;
  camera_pose?: CameraPoseMetric | null;
  boat_pose?: BoatPoseMetric | null;
  target_pose?: TargetPoseMetric | null;
  world_map?: WorldMapInfo | null;
  map_scan?: MapScanInfo | null;
  tracking?: TrackingInfo | null;
  recording?: RecordingInfo | null;
  error: string | null;
};

const TAG_ROLES: Record<number, string> = {
  0: '0:보트',
  1: '1:동(+X)',
  2: '2:서(-X)',
  3: '3:남(-Y)',
  4: '4:북(+Y)',
  20: '20:목표',
};

export function CameraYoloPanel({ compact = false }: { compact?: boolean } = {}) {
  const { data: status, offline } = useSharedCameraStatus<CameraStatus>(true);
  const [switching, setSwitching] = useState(false);
  const [streamError, setStreamError] = useState(false);
  const [streamKey, setStreamKey] = useState(1);
  const [configError, setConfigError] = useState('');

  useEffect(() => {
    if (!streamError || !status?.running) return;
    const t = setTimeout(() => {
      setStreamError(false);
      setStreamKey((k) => k + 1);
    }, 1500);
    return () => clearTimeout(t);
  }, [streamError, status?.running]);

  async function updateConfig(patch: {
    model?: string;
    camera?: number;
    conf?: number;
    recalibrate?: boolean;
    track_enabled?: boolean;
    patrol_enabled?: boolean;
    reset_world_map?: boolean;
    start_map_scan?: boolean;
    freeze_map?: boolean;
    unfreeze_map?: boolean;
    track_tag?: number;
    invert_pan?: boolean;
    invert_tilt?: boolean;
    swap_axes?: boolean;
    speed?: 'slow' | 'normal' | 'fast';
    nudge_pan?: number;
    nudge_tilt?: number;
    recenter?: boolean;
    calibration_locked?: boolean;
    record_enabled?: boolean;
    record_fps?: number;
    rotate_deg?: number;
  }) {
    setSwitching(true);
    setConfigError('');
    try {
      const res = await fetch('/camera/config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(patch),
        signal: AbortSignal.timeout(1500),
      });
      if (!res.ok) {
        const body = await res.json().catch(() => ({}));
        throw new Error(typeof body?.error === 'string' ? body.error : `HTTP ${res.status}`);
      }
      const updated = (await res.json().catch(() => null)) as { recording?: RecordingInfo | null } | null;
      if (updated?.recording) {
        patchSharedCameraStatus((prev) => (prev ? { ...prev, recording: updated.recording } : prev));
      }
      if (patch.camera !== undefined) {
        setStreamError(false);
        setStreamKey((k) => k + 1);
      }
    } catch (err) {
      setConfigError(err instanceof Error ? err.message : '설정 변경 실패');
    } finally {
      setSwitching(false);
    }
  }

  if (offline || !status) {
    return (
      <section className="rounded-2xl border border-slate-200 bg-white p-5 shadow-sm" aria-label="노트북 카메라 YOLO 미리보기">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-2">
            <Camera className="h-5 w-5 text-slate-500" />
            <h2 className="text-base font-bold text-slate-900">실시간 카메라 · 요구조자 탐지 · AprilTag 25h9</h2>
          </div>
          <span className="rounded-full bg-slate-100 px-3 py-1 text-xs font-semibold text-slate-600">카메라 스트림 미실행</span>
        </div>
        <p className="mt-2 text-xs text-slate-600">
          로컬 카메라 스트림을 보려면 <code className="rounded bg-slate-100 px-1.5 py-0.5">.venv/bin/python vision/camera_stream.py --camera auto --port 8795 --model rescue-yolo --conf 0.35</code>를 실행하세요.
        </p>
      </section>
    );
  }

  const placement = status.calibration?.placement_status ?? (status.calibration?.calibrated ? 'partial' : 'error');
  const missingLabels = (status.calibration?.missing_anchor_tags ?? []).map((id) => TAG_ROLES[id] ?? `ID:${id}`);
  const borderClass =
    placement === 'ok'
      ? 'border-4 border-emerald-500'
      : placement === 'partial'
        ? 'border-4 border-amber-400'
        : 'border-4 border-rose-500';

  const videoFrame = (
    <div className={`relative overflow-hidden rounded-xl bg-slate-950 ${borderClass}`}>
      {!streamError ? (
        <img
          src={`/camera/stream?v=${streamKey}`}
          alt="실시간 카메라 YOLO 및 AprilTag 25h9 영상"
          onError={() => setStreamError(true)}
          className={`${compact ? 'h-[380px] xl:h-[440px]' : 'max-h-[540px]'} w-full bg-slate-950 object-contain`}
        />
      ) : (
        <div className="grid h-64 place-items-center p-6 text-center text-sm text-slate-300">
          <div>
            <p>영상 스트림 연결이 끊겼습니다. 자동 재연결 중...</p>
            <button
              type="button"
              onClick={() => {
                setStreamError(false);
                setStreamKey((k) => k + 1);
              }}
              className="mt-3 rounded-lg bg-teal-700 px-3 py-1.5 text-xs font-semibold text-white hover:bg-teal-800 cursor-pointer"
            >
              지금 다시 연결
            </button>
          </div>
        </div>
      )}
      {placement === 'error' && (
        <div className="bg-rose-600/95 px-3 py-1.5 text-xs font-bold text-white">
          적절한 위치에 카메라를 설치해주세요 — 수조 바닥 동·서·남·북 AprilTag(1~4) 미감지
        </div>
      )}
      {placement === 'partial' && missingLabels.length > 0 && (
        <div className="bg-amber-500/95 px-3 py-1 text-xs font-semibold text-slate-950">
          부분 감지 (누락: {missingLabels.join(', ')}) — 카메라 각도 조정 권장
        </div>
      )}
    </div>
  );

  const toolbarSection = (
    <div className="space-y-2">
      <div className="flex flex-wrap items-center gap-1.5">
        <span className="text-xs font-semibold text-slate-600">카메라:</span>
        {(status.available_cameras?.length
          ? status.available_cameras
          : [{ id: status.camera, label: `카메라 (#${status.camera})` }]
        ).map((cam) => (
          <button
            key={cam.id}
            type="button"
            disabled={switching}
            onClick={() => void updateConfig({ camera: cam.id })}
            className={`rounded-lg border px-2.5 py-1 text-xs font-semibold cursor-pointer ${
              status.camera === cam.id
                ? 'border-teal-700 bg-teal-700 text-white'
                : 'border-slate-200 bg-white text-slate-700 hover:bg-slate-50'
            }`}
          >
            {cam.label}
          </button>
        ))}
      </div>

      <div className="flex flex-wrap items-center gap-1.5">
        <span className="text-xs font-semibold text-slate-600">화면 회전:</span>
        {[0, 90, 180, 270].map((deg) => (
          <button
            key={deg}
            type="button"
            disabled={switching}
            onClick={() => void updateConfig({ rotate_deg: deg })}
            className={`rounded-lg border px-2 py-1 font-mono text-xs font-semibold cursor-pointer ${
              (status.rotate_deg ?? 90) === deg
                ? 'border-indigo-700 bg-indigo-700 text-white'
                : 'border-slate-200 bg-white text-slate-700 hover:bg-slate-50'
            }`}
          >
            {deg === 90 ? '90°↻' : deg === 270 ? '270°↺' : `${deg}°`}
          </button>
        ))}
      </div>

      <div className="flex flex-wrap items-center gap-1.5">
        <span className="text-xs font-semibold text-slate-600">모델:</span>
        {status.available_models.map((item) => (
          <button
            key={item.key}
            type="button"
            disabled={switching}
            onClick={() => void updateConfig({ model: item.key })}
            className={`rounded-lg border px-2.5 py-1 text-xs font-semibold cursor-pointer ${
              status.model === item.key
                ? 'border-blue-700 bg-blue-700 text-white'
                : 'border-slate-200 bg-white text-slate-700 hover:bg-slate-50'
            }`}
          >
            {item.label}
          </button>
        ))}
      </div>

      {status.model !== 'pink-rule' && (
        <div className="flex flex-wrap items-center gap-1.5">
          <span className="text-xs font-semibold text-slate-600">신뢰도 (conf):</span>
          {[0.15, 0.25, 0.35, 0.5, 0.65].map((value) => (
            <button
              key={value}
              type="button"
              disabled={switching}
              onClick={() => void updateConfig({ conf: value })}
              className={`rounded-lg border px-2.5 py-1 font-mono text-xs font-semibold cursor-pointer ${
                Math.abs(status.conf - value) < 0.01
                  ? 'border-slate-900 bg-slate-900 text-white'
                  : 'border-slate-200 bg-white text-slate-700 hover:bg-slate-50'
              }`}
            >
              {value.toFixed(2)}
            </button>
          ))}
        </div>
      )}
      {configError && <p className="text-xs font-semibold text-rose-700">{configError}</p>}
      {status.error && <p className="text-xs font-semibold text-amber-800">{status.error}</p>}
    </div>
  );

  const panTiltCard = (
    <div className={`rounded-xl border border-slate-200 bg-slate-50 ${compact ? 'p-3' : 'p-4'}`}>
      <div className="flex flex-wrap items-center justify-between gap-2">
        <h3 className="flex items-center gap-1.5 text-sm font-bold text-slate-900">
          <Crosshair className="h-4 w-4 text-teal-700" />
          ID 0 팬틸트 자동 추격
        </h3>
        {(() => {
          const tr = status.tracking;
          if (!tr) return null;
          const badgeClass = tr.patrol_enabled
            ? 'bg-indigo-100 text-indigo-900'
            : tr.hold_only
              ? 'bg-blue-100 text-blue-900'
              : !tr.enabled
                ? 'bg-slate-200 text-slate-700'
                : tr.locked
                  ? 'bg-emerald-100 text-emerald-900'
                  : 'bg-amber-100 text-amber-900';
          const badgeText = tr.patrol_enabled
            ? `순회 매핑 · ${tr.patrol_sector ?? ''}`
            : tr.hold_only
              ? '고정 홀드'
              : !tr.enabled
                ? '추격 중지'
                : tr.locked
                  ? `ID #${tr.target_id} 잠금`
                  : `ID #${tr.target_id} 탐색 중`;
          return <span className={`rounded-full px-2.5 py-0.5 text-[11px] font-bold ${badgeClass}`}>{badgeText}</span>;
        })()}
      </div>
      {status.tracking ? (
        <div className="mt-2.5 space-y-2">
          <div className="flex flex-wrap items-center gap-2">
            <button
              type="button"
              disabled={switching}
              onClick={() => void updateConfig({ patrol_enabled: !status.tracking!.patrol_enabled })}
              className={`inline-flex items-center gap-1.5 rounded-lg border px-2.5 py-1 text-xs font-semibold cursor-pointer ${
                status.tracking.patrol_enabled
                  ? 'border-indigo-700 bg-indigo-700 text-white hover:bg-indigo-800'
                  : 'border-slate-300 bg-white text-slate-800 hover:bg-slate-100'
              }`}
            >
              <Compass className="h-3.5 w-3.5" />
              {status.tracking.patrol_enabled ? '동서남북 순회 중 (ON)' : '동서남북 순회 매핑'}
            </button>
            <button
              type="button"
              disabled={switching}
              onClick={() => void updateConfig({ track_enabled: !status.tracking!.enabled, track_tag: 0 })}
              className={`inline-flex items-center gap-1.5 rounded-lg border px-2.5 py-1 text-xs font-semibold cursor-pointer ${
                status.tracking.enabled
                  ? 'border-emerald-700 bg-emerald-700 text-white hover:bg-emerald-800'
                  : 'border-slate-300 bg-white text-slate-800 hover:bg-slate-100'
              }`}
            >
              <Crosshair className="h-3.5 w-3.5" />
              {status.tracking.enabled ? 'ID 0 추격 중 (ON)' : 'ID 0 추격 시작'}
            </button>
            <button
              type="button"
              disabled={switching}
              onClick={() => void updateConfig({ recenter: true })}
              className="inline-flex items-center gap-1 rounded-lg border border-slate-300 bg-white px-2.5 py-1 text-xs font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer"
            >
              <RotateCcw className="h-3.5 w-3.5" />
              중앙 복귀 (90°)
            </button>
          </div>
          <div className="flex flex-wrap items-center gap-3 text-xs text-slate-700">
            <label className="inline-flex items-center gap-1.5 cursor-pointer">
              <input
                type="checkbox"
                checked={status.tracking.invert_pan}
                disabled={switching}
                onChange={(e) => void updateConfig({ invert_pan: e.target.checked })}
                className="rounded border-slate-300"
              />
              <span>팬 반전</span>
            </label>
            <label className="inline-flex items-center gap-1.5 cursor-pointer">
              <input
                type="checkbox"
                checked={status.tracking.invert_tilt}
                disabled={switching}
                onChange={(e) => void updateConfig({ invert_tilt: e.target.checked })}
                className="rounded border-slate-300"
              />
              <span>틸트 반전</span>
            </label>
            <label className="inline-flex items-center gap-1.5 cursor-pointer">
              <input
                type="checkbox"
                checked={status.tracking.swap_axes === true}
                disabled={switching}
                onChange={(e) => void updateConfig({ swap_axes: e.target.checked })}
                className="rounded border-slate-300"
              />
              <span>축 교환</span>
            </label>
            <span className="font-mono text-[11px] text-slate-500">
              {status.tracking.pantilt_mode === 'pi' ? '실물 Pi' : status.tracking.pantilt_mode === 'mock' ? '모의 팬틸트' : '팬틸트 대기'}
            </span>
          </div>
          <div className="flex flex-wrap items-center gap-1.5">
            <span className="text-[11px] font-semibold text-slate-600 mr-0.5">속도:</span>
            {([
              ['slow', '천천히'],
              ['normal', '보통'],
              ['fast', '빠르게'],
            ] as const).map(([key, label]) => (
              <button
                key={key}
                type="button"
                disabled={switching}
                onClick={() => void updateConfig({ speed: key })}
                className={`rounded border px-2 py-0.5 text-[11px] font-semibold cursor-pointer ${
                  (status.tracking?.speed ?? 'normal') === key
                    ? 'border-teal-700 bg-teal-700 text-white'
                    : 'border-slate-300 bg-white text-slate-700 hover:bg-slate-100'
                }`}
              >
                {label}
              </button>
            ))}
          </div>
          <div className="flex flex-wrap items-center gap-1.5">
            <button type="button" disabled={switching} onClick={() => void updateConfig({ nudge_pan: -5 })} className="rounded border border-slate-300 bg-white px-2 py-0.5 text-[11px] font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer">팬 -5°</button>
            <button type="button" disabled={switching} onClick={() => void updateConfig({ nudge_pan: 5 })} className="rounded border border-slate-300 bg-white px-2 py-0.5 text-[11px] font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer">팬 +5°</button>
            <button type="button" disabled={switching} onClick={() => void updateConfig({ nudge_tilt: -5 })} className="rounded border border-slate-300 bg-white px-2 py-0.5 text-[11px] font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer">틸트 -5°</button>
            <button type="button" disabled={switching} onClick={() => void updateConfig({ nudge_tilt: 5 })} className="rounded border border-slate-300 bg-white px-2 py-0.5 text-[11px] font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer">틸트 +5°</button>
          </div>
          <div className="flex flex-wrap items-center justify-between gap-2 border-t border-slate-200 pt-1.5 font-mono text-[11px] text-slate-700">
            <span>
              Pan {status.tracking.pan_deg.toFixed(1)}° · Tilt {status.tracking.tilt_deg.toFixed(1)}°
            </span>
            <span>
              {status.tracking.error_px
                ? `오차 (${status.tracking.error_px[0] >= 0 ? '+' : ''}${status.tracking.error_px[0].toFixed(0)}, ${status.tracking.error_px[1] >= 0 ? '+' : ''}${status.tracking.error_px[1].toFixed(0)})px`
                : `명령 ${status.tracking.commands_sent}회`}
            </span>
          </div>
          {status.tracking.error && (
            <p className="text-[11px] font-semibold text-amber-800">{status.tracking.error}</p>
          )}
        </div>
      ) : (
        <p className="mt-2 text-xs text-slate-500">팬틸트 추격 상태 확인 중...</p>
      )}
    </div>
  );

  const tagsCard = (
    <div className={`rounded-xl border border-slate-200 bg-slate-50 ${compact ? 'p-3' : 'p-4'}`}>
      <h3 className="flex items-center gap-1.5 text-sm font-bold text-slate-900">
        <Tag className="h-4 w-4 text-teal-700" />
        검출된 AprilTag 25h9
      </h3>
      {status.tags.length > 0 ? (
        <div className="mt-2 flex flex-wrap gap-1.5">
          {status.tags.map((id) => (
            <span key={id} className="rounded-full bg-teal-100 px-2.5 py-0.5 font-mono text-[11px] font-semibold text-teal-900">
              {TAG_ROLES[id] ?? `ID:${id}`}
            </span>
          ))}
        </div>
      ) : (
        <p className="mt-1.5 text-xs text-slate-500">검출된 태그 없음 (0:보트, 1:동, 2:서, 3:남, 4:북)</p>
      )}
      <div className="mt-2.5 flex flex-wrap items-center justify-between gap-2 border-t border-slate-200 pt-2 text-xs">
        <div>
          <span className={`font-semibold ${status.calibration?.calibrated ? 'text-teal-800' : 'text-amber-800'}`}>
            {status.calibration?.locked
              ? '카메라 좌표 고정됨'
              : status.calibration?.calibrated
                ? `앵커 ${status.calibration.anchor_tags.join(',')} · ${status.calibration.reproj_px ?? '—'}px`
                : '바닥 앵커(1~4) 보정 대기 중'}
          </span>
          {(status.camera_pose ?? status.calibration?.camera_pose) && (() => {
            const cp = status.camera_pose ?? status.calibration!.camera_pose!;
            return (
              <p className="mt-0.5 flex flex-wrap items-center gap-1.5 font-mono text-[11px] text-blue-700">
                <span>카메라 ({cp.x_m.toFixed(2)}, {cp.y_m.toFixed(2)}, {cp.z_m.toFixed(2)})m</span>
                {status.calibration?.mount_fixed && (
                  <span className="rounded bg-emerald-100 px-1.5 py-0.5 font-sans text-[10px] font-bold text-emerald-800">
                    거치대 좌표 고정됨
                  </span>
                )}
              </p>
            );
          })()}
          {status.boat_pose && (
            <p className="mt-0.5 font-mono text-[11px] text-slate-600">
              보트 ({status.boat_pose.x_m.toFixed(2)}, {status.boat_pose.y_m.toFixed(2)})m · {status.boat_pose.yaw_deg.toFixed(0)}°
            </p>
          )}
        </div>
        <div className="flex flex-wrap items-center gap-1.5">
          <button
            type="button"
            disabled={switching || !status.calibration?.calibrated}
            onClick={() => void updateConfig({ calibration_locked: !status.calibration?.locked })}
            className={`inline-flex items-center gap-1 rounded-md border px-2 py-1 text-[11px] font-semibold cursor-pointer disabled:opacity-45 ${
              status.calibration?.locked
                ? 'border-emerald-700 bg-emerald-700 text-white hover:bg-emerald-800'
                : 'border-blue-300 bg-blue-50 text-blue-800 hover:bg-blue-100'
            }`}
          >
            {status.calibration?.locked ? <Lock className="h-3 w-3" /> : <Unlock className="h-3 w-3" />}
            {status.calibration?.locked ? '고정됨' : '위치 고정'}
          </button>
          <button
            type="button"
            disabled={switching}
            onClick={() => void updateConfig({ recalibrate: true })}
            className="rounded-md border border-slate-300 bg-white px-2 py-1 text-[11px] font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer"
          >
            즉시 보정
          </button>
        </div>
      </div>
    </div>
  );

  const detectionsCard = (
    <div className={`rounded-xl border border-slate-200 bg-slate-50 ${compact ? 'p-3' : 'p-4'}`}>
      <div className="flex items-center justify-between">
        <h3 className="text-sm font-bold text-slate-900">요구조자 실시간 검출 ({status.detections.length})</h3>
        <span className="font-mono text-xs text-slate-500">
          {status.model === 'pink-rule' ? '룰베이스 (핑크)' : `conf ≥ ${status.conf.toFixed(2)}`}
        </span>
      </div>
      {status.detections.length > 0 ? (
        <ul className="mt-2 max-h-36 space-y-1 overflow-auto text-xs">
          {status.detections.map((det, idx) => (
            <li key={`${det.label}-${idx}`} className="flex items-center justify-between rounded-lg bg-white px-2.5 py-1.5 border border-slate-200">
              <span className="font-semibold text-slate-800">{det.label}</span>
              <span className="font-mono font-semibold text-blue-700">{(det.conf * 100).toFixed(1)}%</span>
            </li>
          ))}
        </ul>
      ) : (
        <p className="mt-1.5 text-xs text-slate-500">검출 없음</p>
      )}
    </div>
  );

  const recordingCard = (
    <div className={`rounded-xl border border-slate-200 bg-slate-50 ${compact ? 'p-3' : 'p-4'} space-y-2`}>
      <div className="flex flex-wrap items-center justify-between gap-2">
        <h3 className="flex items-center gap-1.5 text-sm font-bold text-slate-900">
          <FolderOpen className="h-4 w-4 text-rose-700" />
          Raw 영상 + 핑크 JSON 녹화
        </h3>
        {status.recording?.active ? (
          <span className="inline-flex items-center gap-1 rounded-full bg-rose-100 px-2.5 py-0.5 text-[11px] font-bold text-rose-800">
            <Circle className="h-2 w-2 fill-rose-600 text-rose-600 animate-pulse" />
            REC
          </span>
        ) : (
          <span className="rounded-full bg-slate-200 px-2.5 py-0.5 text-[11px] font-semibold text-slate-700">
            대기
          </span>
        )}
      </div>

      <div className="flex flex-wrap items-center justify-between gap-2">
        <button
          type="button"
          data-testid="record-toggle-btn"
          disabled={switching}
          onClick={() => void updateConfig({ record_enabled: !(status.recording?.active === true) })}
          className={`inline-flex items-center gap-1.5 rounded-lg border px-2.5 py-1 text-xs font-semibold cursor-pointer disabled:opacity-45 ${
            status.recording?.active
              ? 'border-rose-700 bg-rose-600 text-white hover:bg-rose-700'
              : 'border-rose-300 bg-white text-rose-800 hover:bg-rose-50'
          }`}
        >
          {status.recording?.active ? (
            <>
              <Square className="h-3.5 w-3.5 fill-current" />
              <span>녹화 중지</span>
            </>
          ) : (
            <>
              <Circle className="h-3.5 w-3.5 fill-rose-600 text-rose-600" />
              <span>녹화 시작 (0.png..)</span>
            </>
          )}
        </button>

        <div className="flex items-center gap-1">
          <span className="text-[11px] font-semibold text-slate-600 mr-0.5">FPS:</span>
          {([
            [0, '전체'],
            [10, '10'],
            [5, '5'],
          ] as const).map(([fpsVal, label]) => {
            const curFps = status.recording?.target_fps ?? null;
            const active = (fpsVal === 0 && curFps === null) || (fpsVal > 0 && curFps !== null && Math.abs(curFps - fpsVal) < 0.1);
            return (
              <button
                key={fpsVal}
                type="button"
                disabled={switching}
                onClick={() => void updateConfig({ record_fps: fpsVal })}
                className={`rounded border px-2 py-0.5 text-[11px] font-semibold cursor-pointer ${
                  active
                    ? 'border-slate-900 bg-slate-900 text-white'
                    : 'border-slate-300 bg-white text-slate-700 hover:bg-slate-100'
                }`}
              >
                {label}
              </button>
            );
          })}
        </div>
      </div>

      {status.recording && (
        <div className="space-y-1 border-t border-slate-200 pt-1.5 text-[11px] text-slate-700 font-mono">
          <div className="flex flex-wrap items-center justify-between gap-2">
            <span>
              저장 <strong>{status.recording.frames_saved}</strong>장 · 검출 <strong>{status.recording.frames_detected}</strong>장
            </span>
            <span className={status.recording.dropped > 0 ? 'text-rose-700 font-bold' : 'text-slate-500'}>
              드롭 {status.recording.dropped}
            </span>
          </div>
          {(status.recording.session_dir ?? status.recording.last_session_dir) && (() => {
            const fullPath = status.recording!.session_dir ?? status.recording!.last_session_dir!;
            const shortPath = fullPath.split('/').slice(-2).join('/');
            return (
              <p className="truncate text-slate-500" title={fullPath}>
                세션: {shortPath}
              </p>
            );
          })()}
          {status.recording.error && (
            <p className="font-sans font-semibold text-rose-700">{status.recording.error}</p>
          )}
        </div>
      )}
    </div>
  );

  const worldMap = status.world_map ?? null;
  const mapScan = status.map_scan ?? null;
  const cal = status.calibration;
  const mapFrozen = Boolean(cal?.map_frozen || worldMap?.map_frozen);
  const worldMapCard = (
    <div className={`rounded-xl border border-slate-200 bg-slate-50 ${compact ? 'p-3' : 'p-4'} space-y-2`}>
      <div className="flex flex-wrap items-center justify-between gap-2">
        <h3 className="flex items-center gap-1.5 text-sm font-bold text-slate-900">
          <Compass className="h-4 w-4 text-indigo-700" />
          글로벌 좌표계 · 정적 맵 동결
        </h3>
        <div className="flex flex-wrap items-center gap-1.5">
          {mapFrozen ? (
            <span className="inline-flex items-center gap-1 rounded-full bg-emerald-100 px-2 py-0.5 font-mono text-[11px] font-bold text-emerald-900">
              <Lock className="h-3 w-3" />
              MAP FROZEN
            </span>
          ) : mapScan?.state === 'scanning' ? (
            <span className="rounded-full bg-amber-100 px-2 py-0.5 font-mono text-[11px] font-bold text-amber-900">
              스캔 중 ({status.tracking?.scan_once_progress ?? `${mapScan.frame_count}`})
            </span>
          ) : null}
          <span className="rounded-full bg-indigo-100 px-2 py-0.5 font-mono text-[11px] font-bold text-indigo-900">
            {worldMap ? `${worldMap.coverage_pct}% (${worldMap.mapped_anchors.length}/4)` : '—'}
          </span>
        </div>
      </div>

      <div className="flex flex-wrap items-center gap-1.5">
        <button
          type="button"
          data-testid="start-map-scan-btn"
          disabled={switching}
          onClick={() => void updateConfig({ start_map_scan: true })}
          className="inline-flex items-center gap-1 rounded border border-indigo-700 bg-indigo-700 px-2 py-0.5 text-[11px] font-semibold text-white hover:bg-indigo-800 cursor-pointer"
        >
          <RotateCcw className="h-3 w-3" />
          1회 맵 보정·동결
        </button>
        {!mapFrozen ? (
          <button
            type="button"
            disabled={switching || !mapScan || mapScan.covisible_frames < 1}
            onClick={() => void updateConfig({ freeze_map: true })}
            className="inline-flex items-center gap-1 rounded border border-emerald-700 bg-white px-2 py-0.5 text-[11px] font-semibold text-emerald-800 hover:bg-emerald-50 cursor-pointer disabled:opacity-45"
          >
            <Lock className="h-3 w-3" />
            즉시 동결
          </button>
        ) : (
          <button
            type="button"
            disabled={switching}
            onClick={() => void updateConfig({ unfreeze_map: true })}
            className="inline-flex items-center gap-1 rounded border border-amber-600 bg-white px-2 py-0.5 text-[11px] font-semibold text-amber-800 hover:bg-amber-50 cursor-pointer"
          >
            <Unlock className="h-3 w-3" />
            동결 해제
          </button>
        )}
        <button
          type="button"
          disabled={switching}
          onClick={() => void updateConfig({ reset_world_map: true })}
          className="rounded border border-slate-300 bg-white px-2 py-0.5 text-[11px] font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer"
        >
          맵 초기화
        </button>
      </div>

      {(cal?.frozen_rms_px != null || cal?.servo_model_ready || mapScan?.error || cal?.learned_anchor_xy) && (
        <div className="font-mono text-[11px] text-slate-600 space-y-0.5">
          {cal?.frozen_rms_px != null && (
            <p>
              Pose-Graph RMS <strong>{cal.frozen_rms_px.toFixed(2)}px</strong>
              {' · '}서보 모델{' '}
              <strong>
                {cal.servo_model_ready && cal.servo_model_rms_deg != null
                  ? `OK (${cal.servo_model_rms_deg.toFixed(2)}°)`
                  : '미보정'}
              </strong>
              {cal.update_mode ? ` · 모드 ${cal.update_mode}` : ''}
              {(mapScan?.loaded_from_disk || mapScan?.saved_path) ? ' · 디스크 저장됨' : ''}
            </p>
          )}
          {cal?.map_frozen && cal?.learned_anchor_xy && Object.keys(cal.learned_anchor_xy).length > 0 && (
            <p className="text-[10px] text-slate-500">
              동결 좌표:{' '}
              {Object.entries(cal.learned_anchor_xy)
                .map(([tid, xy]) => `#${tid}(${xy[0].toFixed(2)},${xy[1].toFixed(2)})`)
                .join(' ')}
            </p>
          )}
          {(() => {
            const distMap =
              mapScan?.pair_distances_m && Object.keys(mapScan.pair_distances_m).length > 0
                ? mapScan.pair_distances_m
                : mapScan?.live_pair_distances_m;
            if (!distMap || Object.keys(distMap).length === 0) return null;
            return (
              <p className="text-[10px] text-slate-600">
                태그 간 실측거리:{' '}
                {Object.entries(distMap)
                  .map(([pair, dist]) => `#${pair.replace('-', '↔#')} ${Number(dist).toFixed(2)}m`)
                  .join(' · ')}
                {mapScan?.relocation_detected && (
                  <span className="ml-1.5 rounded bg-amber-100 px-1 py-0.5 font-sans font-bold text-amber-800">
                    재배치 감지 · 자동 재정합
                  </span>
                )}
              </p>
            );
          })()}
          {mapScan?.error && <p className="font-sans font-semibold text-rose-700">{mapScan.error}</p>}
        </div>
      )}

      {worldMap ? (
        <>
          <div className="flex flex-wrap gap-1.5">
            {['1', '2', '3', '4'].map((key) => {
              const a = worldMap.anchors[key];
              if (!a) return null;
              const cls = a.visible
                ? 'border-emerald-300 bg-emerald-100 text-emerald-900'
                : a.mapped
                  ? 'border-teal-200 bg-teal-50 text-teal-800'
                  : 'border-slate-200 bg-white text-slate-500';
              return (
                <span key={key} className={`rounded-full border px-2 py-0.5 font-mono text-[11px] font-semibold ${cls}`}>
                  {a.label} {a.visible ? '실시간' : a.mapped ? `${a.age_s ?? 0}s전` : '미관측'}
                </span>
              );
            })}
          </div>

          <div className="space-y-1.5 text-[11px]">
            <div className="rounded-lg border border-slate-200 bg-white px-2.5 py-1.5">
              <div className="flex items-center justify-between gap-2">
                <span className="font-bold text-slate-800">보트 글로벌 위치</span>
                {worldMap.boat ? (
                  <span className={`rounded-full px-2 py-0.5 font-bold ${worldMap.boat.observed ? 'bg-emerald-100 text-emerald-900' : 'bg-amber-100 text-amber-900'}`}>
                    {worldMap.boat.observed ? '실시간' : `예측 (${worldMap.boat.age_s.toFixed(1)}s)`}
                  </span>
                ) : (
                  <span className="text-slate-400">미관측</span>
                )}
              </div>
              {worldMap.boat && (
                <p className="mt-1 font-mono text-slate-700">
                  ({worldMap.boat.x_m.toFixed(2)}, {worldMap.boat.y_m.toFixed(2)})m · {(worldMap.boat.yaw_deg ?? 0).toFixed(0)}°
                  {' | '}v=({worldMap.boat.vx_mps.toFixed(2)}, {worldMap.boat.vy_mps.toFixed(2)})
                  {' '}a=({worldMap.boat.ax_mps2.toFixed(2)}, {worldMap.boat.ay_mps2.toFixed(2)})
                </p>
              )}
            </div>

            <div className="rounded-lg border border-slate-200 bg-white px-2.5 py-1.5">
              <div className="flex items-center justify-between gap-2">
                <span className="font-bold text-pink-700">피구조자 글로벌 위치</span>
                {worldMap.target ? (
                  <span className={`rounded-full px-2 py-0.5 font-bold ${worldMap.target.observed ? 'bg-emerald-100 text-emerald-900' : 'bg-amber-100 text-amber-900'}`}>
                    {worldMap.target.observed ? '실시간' : `예측 (${worldMap.target.age_s.toFixed(1)}s)`}
                  </span>
                ) : (
                  <span className="text-slate-400">미관측</span>
                )}
              </div>
              {worldMap.target && (
                <p className="mt-1 font-mono text-slate-700">
                  ({worldMap.target.x_m.toFixed(2)}, {worldMap.target.y_m.toFixed(2)})m
                  {' | '}v=({worldMap.target.vx_mps.toFixed(2)}, {worldMap.target.vy_mps.toFixed(2)})
                  {' '}a=({worldMap.target.ax_mps2.toFixed(2)}, {worldMap.target.ay_mps2.toFixed(2)})
                </p>
              )}
            </div>
          </div>
        </>
      ) : (
        <p className="text-xs text-slate-500">글로벌 맵 초기화 대기 중...</p>
      )}
    </div>
  );

  return (
    <section className="overflow-hidden rounded-2xl border border-slate-200 bg-white shadow-sm flex flex-col h-full" aria-label="노트북 카메라 YOLO 미리보기">
      <div className={`flex flex-wrap items-center justify-between gap-2 border-b border-slate-200 ${compact ? 'px-4 py-2.5' : 'px-5 py-4'}`}>
        <div className="flex items-center gap-2">
          <Video className="h-4 w-4 text-teal-700 shrink-0" />
          <div>
            <h2 className={`${compact ? 'text-sm' : 'text-base'} font-bold text-slate-900`}>실시간 카메라 · 요구조자 탐지 · AprilTag 25h9</h2>
            <p className="text-[11px] text-slate-600">
              카메라 #{status.camera} · {status.resolution[0]}×{status.resolution[1]} · {status.fps.toFixed(1)} FPS · {status.family.replace('DICT_APRILTAG_', '')}
            </p>
          </div>
        </div>
        <div className="flex flex-wrap items-center gap-2 text-xs font-semibold">
          {status.model_loading && (
            <span className="rounded-full bg-blue-50 px-2.5 py-0.5 text-blue-800">모델 로딩 중...</span>
          )}
          <span className={`rounded-full px-2.5 py-0.5 ${status.running ? 'bg-teal-50 text-teal-800' : 'bg-amber-50 text-amber-900'}`}>
            {status.running ? '스트리밍 중' : '대기'}
          </span>
          <button
            type="button"
            onClick={() => {
              setStreamError(false);
              setStreamKey((k) => k + 1);
            }}
            className="inline-flex items-center gap-1 rounded-lg border border-slate-200 bg-white px-2 py-1 text-slate-700 hover:bg-slate-50 cursor-pointer"
          >
            <RefreshCw className="h-3.5 w-3.5" />
            새로고침
          </button>
        </div>
      </div>

      {compact ? (
        <div className="p-3.5 space-y-3 flex-1 flex flex-col">
          {videoFrame}
          {toolbarSection}
          <div className="grid sm:grid-cols-2 gap-3 items-start">
            <div className="space-y-3">
              {panTiltCard}
              {worldMapCard}
            </div>
            <div className="space-y-3">
              {recordingCard}
              {tagsCard}
              {detectionsCard}
            </div>
          </div>
        </div>
      ) : (
        <div className="grid gap-5 p-5 lg:grid-cols-[minmax(0,1.45fr)_minmax(0,1fr)]">
          <div className="space-y-3">
            {videoFrame}
            {toolbarSection}
          </div>
          <div className="space-y-4">
            {panTiltCard}
            {worldMapCard}
            {tagsCard}
            {detectionsCard}
            {recordingCard}
          </div>
        </div>
      )}
    </section>
  );
}
