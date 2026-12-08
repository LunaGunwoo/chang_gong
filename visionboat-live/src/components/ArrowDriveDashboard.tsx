import { useCallback, useEffect, useRef, useState, type PointerEvent as ReactPointerEvent, type ReactNode } from 'react';
import { ArrowDown, ArrowLeft, ArrowRight, ArrowUp, CircleStop, Compass, Database, Gamepad2, Play, RefreshCw, ShieldAlert, Target } from 'lucide-react';
import { reverseCapability } from '../api/boatApi';
import { useSharedCameraStatus, useSharedTelemetry } from '../api/liveFeedStore';
import { type LiveTelemetry, type PoseSource } from '../api/telemetryApi';
import { useBoatApi } from '../hooks/useBoatApi';
import { useXboxGamepad } from '../hooks/useXboxGamepad';
import {
  computeMarineGuidance,
  DEFAULT_GUIDANCE_CONFIG,
  INITIAL_GUIDANCE_STATE,
  type GuidanceOutput,
  type GuidanceState,
} from '../utils/boatGuidance';
import { CameraYoloPanel } from './CameraYoloPanel';

const POSE_SOURCE_LABELS: Record<PoseSource, string> = {
  waiting: '위치 대기',
  camera: '카메라 AprilTag',
  fused: '카메라·IMU 융합',
  predicted: 'IMU 단기 예측',
  imu_fallback: '가속·속도/IMU 예측 유지',
  stale: '위치 만료',
};

type DatasetStatus = {
  enabled: boolean;
  dir: string | null;
  jsonl_file: string | null;
  csv_file: string | null;
  rows: number;
  dropped: number;
  failed: boolean;
};

type KeyId = 'up' | 'down' | 'left' | 'right';

const EMPTY_KEYS: Record<KeyId, boolean> = { up: false, down: false, left: false, right: false };

const KEY_MAP: Record<string, KeyId> = {
  KeyW: 'up',
  ArrowUp: 'up',
  KeyS: 'down',
  ArrowDown: 'down',
  KeyA: 'left',
  ArrowLeft: 'left',
  KeyD: 'right',
  ArrowRight: 'right',
};

export function ArrowDriveDashboard({
  scene3d,
  scene3dExpanded = false,
}: {
  scene3d?: ReactNode;
  scene3dExpanded?: boolean;
} = {}) {
  const [autoRecoverEnabled, setAutoRecoverEnabled] = useState(true);
  const boat = useBoatApi({ autoConnect: true, autoRecover: autoRecoverEnabled });
  const [datasetStatus, setDatasetStatus] = useState<DatasetStatus | null>(null);
  const [forwardPct, setForwardPct] = useState(70);
  const [reversePct, setReversePct] = useState(70);
  const [steerDeg, setSteerDeg] = useState(30);
  const [reversePulse, setReversePulse] = useState(false);
  const [pulseActive, setPulseActive] = useState(true);
  const [pressedKeys, setPressedKeys] = useState<Record<KeyId, boolean>>(EMPTY_KEYS);
  const sharedTel = useSharedTelemetry(true);
  const sharedCam = useSharedCameraStatus<{
    boat_pose?: { x_m: number; y_m: number; yaw_deg: number } | null;
    target_pose?: { x_m: number; y_m: number } | null;
    world_map?: {
      boat?: {
        x_m: number;
        y_m: number;
        yaw_deg: number;
        vx_mps?: number;
        vy_mps?: number;
        observed?: boolean;
        pos_sigma_m?: number;
      } | null;
      target?: { x_m: number; y_m: number } | null;
    } | null;
  }>(true);
  const telemetry = sharedTel.data;
  const [clockWall, setClockWall] = useState(() => Date.now());
  const [autoDriving, setAutoDriving] = useState(false);
  const [serverAutopilot, setServerAutopilot] = useState<{
    active: boolean;
    phase: string;
    last_output?: {
      distance_m?: number | null;
      closing_speed_mps?: number;
      coast_dist_m?: number;
      reason?: string;
    } | null;
    error?: string | null;
  } | null>(null);
  const [stopDistM, setStopDistM] = useState(0.24);
  const [dragTauSec, setDragTauSec] = useState(DEFAULT_GUIDANCE_CONFIG.dragTauSec);
  const [dragIdentifyNote, setDragIdentifyNote] = useState('');
  const [kpGain, setKpGain] = useState(DEFAULT_GUIDANCE_CONFIG.kp);
  const [kiGain, setKiGain] = useState(DEFAULT_GUIDANCE_CONFIG.ki);
  const [kdGain, setKdGain] = useState(DEFAULT_GUIDANCE_CONFIG.kd);
  const [guidancePulseMode, setGuidancePulseMode] = useState(DEFAULT_GUIDANCE_CONFIG.pulseMode);
  const [guidanceStatus, setGuidanceStatus] = useState<GuidanceOutput | null>(null);

  const pressedRef = useRef<Record<KeyId, boolean>>({ ...EMPTY_KEYS });
  const lastCmdRef = useRef<{ throttlePct: number; rudderDeg: number } | null>(null);
  const telemetryRef = useRef<LiveTelemetry | null>(null);
  const camFallbackRef = useRef<{
    boat: {
      x_m: number;
      y_m: number;
      yaw_deg: number;
      vx_mps?: number | null;
      vy_mps?: number | null;
      pos_sigma_m?: number | null;
      pose_source?: string | null;
    } | null;
    target: { x_m: number; y_m: number } | null;
  }>({ boat: null, target: null });
  const guidanceStateRef = useRef<GuidanceState>(INITIAL_GUIDANCE_STATE);
  const pendingAutoStartRef = useRef(false);

  useEffect(() => {
    const timer = setInterval(() => setClockWall(Date.now()), 500);
    return () => clearInterval(timer);
  }, []);

  useEffect(() => {
    const lifecycle = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function pollAutopilot() {
      try {
        const res = await fetch('/api/autopilot/status', {
          cache: 'no-store',
          signal: AbortSignal.any([lifecycle.signal, AbortSignal.timeout(800)]),
        });
        if (res.ok) {
          const data = await res.json();
          if (!lifecycle.signal.aborted) setServerAutopilot(data);
        }
      } catch {
        // Ignore transient disconnect
      } finally {
        if (!lifecycle.signal.aborted) {
          timer = setTimeout(() => void pollAutopilot(), serverAutopilot?.active ? 250 : 1500);
        }
      }
    }
    void pollAutopilot();
    return () => {
      lifecycle.abort();
      clearTimeout(timer);
    };
  }, [serverAutopilot?.active]);

  useEffect(() => {
    const lifecycle = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function pollDataset() {
      try {
        const res = await fetch('/api/dataset/status', {
          cache: 'no-store',
          signal: AbortSignal.any([lifecycle.signal, AbortSignal.timeout(1000)]),
        });
        if (res.ok) {
          const data = (await res.json()) as DatasetStatus;
          if (!lifecycle.signal.aborted) setDatasetStatus(data);
        }
      } catch {
        // Ignore transient disconnect while polling dataset status.
      } finally {
        if (!lifecycle.signal.aborted) timer = setTimeout(() => void pollDataset(), 1500);
      }
    }
    void pollDataset();
    return () => {
      lifecycle.abort();
      clearTimeout(timer);
    };
  }, []);

  useEffect(() => {
    telemetryRef.current = sharedTel.data;
  }, [sharedTel.data, sharedTel.updatedAt]);

  useEffect(() => {
    const camJson = sharedCam.data;
    const wb = camJson?.world_map?.boat;
    const bp = camJson?.boat_pose ?? wb;
    const tp = camJson?.target_pose ?? camJson?.world_map?.target;
    camFallbackRef.current = {
      boat:
        bp && Number.isFinite(bp.x_m) && Number.isFinite(bp.y_m) && Number.isFinite(bp.yaw_deg)
          ? {
              x_m: bp.x_m,
              y_m: bp.y_m,
              yaw_deg: bp.yaw_deg,
              vx_mps: typeof wb?.vx_mps === 'number' && Number.isFinite(wb.vx_mps) ? wb.vx_mps : null,
              vy_mps: typeof wb?.vy_mps === 'number' && Number.isFinite(wb.vy_mps) ? wb.vy_mps : null,
              pos_sigma_m: typeof wb?.pos_sigma_m === 'number' && Number.isFinite(wb.pos_sigma_m) ? wb.pos_sigma_m : null,
              pose_source: wb ? (wb.observed === false ? 'imu_fallback' : 'camera') : 'camera',
            }
          : null,
      target:
        tp && Number.isFinite(tp.x_m) && Number.isFinite(tp.y_m)
          ? { x_m: tp.x_m, y_m: tp.y_m }
          : null,
    };
  }, [sharedCam.data, sharedCam.updatedAt]);

  const capability = boat.status ? reverseCapability(boat.status) : null;
  const reverseAllowed = Boolean(capability?.supported);
  const age = boat.receivedAt ? Math.max(0, clockWall - boat.receivedAt) : null;
  const output = boat.connected && age !== null && age < 1000 ? boat.status?.output : null;

  const handleStartDrive = useCallback(() => {
    if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
    if (boat.connected && boat.status?.state === 'stopped') {
      void boat.arm();
    } else {
      void boat.connect();
    }
  }, [boat.connected, boat.status?.state, boat.arm, boat.connect]);

  const clearAllKeys = useCallback(() => {
    const cleared = { ...EMPTY_KEYS };
    pressedRef.current = cleared;
    setPressedKeys(cleared);
  }, []);

  const handleEmergencyStop = useCallback(() => {
    pendingAutoStartRef.current = false;
    setAutoDriving(false);
    clearAllKeys();
    void fetch('/api/autopilot/stop', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: '{}',
    }).catch(() => undefined);
    void boat.stop();
  }, [clearAllKeys, boat.stop]);

  const toggleServerAutopilot = useCallback(async () => {
    if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
    clearAllKeys();
    setAutoDriving(false);
    pendingAutoStartRef.current = false;
    try {
      if (serverAutopilot?.active) {
        const res = await fetch('/api/autopilot/stop', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: '{}',
        });
        if (res.ok) setServerAutopilot(await res.json());
      } else {
        const res = await fetch('/api/autopilot/start', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            stop_dist_m: stopDistM,
            drag_tau_s: dragTauSec,
            arrive_hold_ms: 350,
            kp: kpGain,
            ki: kiGain,
            kd: kdGain,
            pulse_mode: guidancePulseMode,
            cruise_forward_pct: forwardPct,
          }),
        });
        if (res.ok) setServerAutopilot(await res.json());
      }
    } catch {
      // Surface status cleanly via polling/alerts
    }
  }, [clearAllKeys, dragTauSec, forwardPct, guidancePulseMode, kdGain, kiGain, kpGain, serverAutopilot?.active, stopDistM]);

  const identifyDragTau = useCallback(async () => {
    try {
      const res = await fetch('/api/autopilot/identify_drag', {
        cache: 'no-store',
        signal: AbortSignal.timeout(1000),
      });
      if (!res.ok) return;
      const data = (await res.json()) as {
        estimated_drag_tau_s: number | null;
        r_squared: number | null;
        segments_used: number;
      };
      if (data.estimated_drag_tau_s != null && Number.isFinite(data.estimated_drag_tau_s)) {
        const clampedTau = Math.max(0.15, Math.min(2.5, data.estimated_drag_tau_s));
        setDragTauSec(clampedTau);
        setDragIdentifyNote(
          `추정 완료: τ=${clampedTau.toFixed(2)}s (R²=${data.r_squared?.toFixed(2) ?? '—'}, ${data.segments_used}구간)`,
        );
      } else {
        setDragIdentifyNote('활주(스로틀 0% 감속) 주행 기록이 부족합니다. 직진 후 정지 1회 후 다시 눌러주세요.');
      }
    } catch {
      setDragIdentifyNote('항력 동정 요청에 실패했습니다.');
    }
  }, []);

  const toggleAutoLaunch = useCallback(() => {
    if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
    if (autoDriving) {
      pendingAutoStartRef.current = false;
      setAutoDriving(false);
      lastCmdRef.current = { throttlePct: 0, rudderDeg: 0 };
      boat.apply({ throttle: 0, rudderDeg: 0 });
      return;
    }
    clearAllKeys();
    if (boat.armed) {
      guidanceStateRef.current = INITIAL_GUIDANCE_STATE;
      setAutoDriving(true);
    } else if (boat.connected && boat.status?.state === 'stopped' && !boat.busy) {
      pendingAutoStartRef.current = true;
      void boat.arm();
    } else if (!boat.connected && !boat.busy) {
      void boat.connect();
    }
  }, [autoDriving, boat, clearAllKeys]);

  const limitsForXbox = boat.status?.limits;
  const xbox = useXboxGamepad({
    limits: {
      minForwardPct: limitsForXbox?.min_throttle_pct ?? 70,
      maxForwardPct: forwardPct,
      reverseSupported: reverseAllowed,
      minReversePct: capability?.supported ? capability.minThrottlePct : 70,
      maxReversePct: reversePct,
      maxSteerDeg: steerDeg,
      reversePulse,
      pulseActive,
    },
    onArm: () => {
      if (!boat.armed && !boat.busy) {
        handleStartDrive();
      }
    },
    onEmergencyStop: handleEmergencyStop,
    onThrottleStep: (deltaPct) => {
      const minAllowed = limitsForXbox?.min_throttle_pct ?? 70;
      const maxAllowed = limitsForXbox?.max_throttle_pct ?? 100;
      setForwardPct((prev) => Math.min(maxAllowed, Math.max(minAllowed, Math.round(prev + deltaPct))));
    },
  });

  const setKeyState = useCallback((key: KeyId, active: boolean) => {
    if (pressedRef.current[key] === active) return;
    const next = { ...pressedRef.current, [key]: active };
    pressedRef.current = next;
    setPressedKeys(next);
  }, []);

  useEffect(() => {
    if (!boat.armed) {
      setAutoDriving(false);
      guidanceStateRef.current = INITIAL_GUIDANCE_STATE;
      lastCmdRef.current = null;
      clearAllKeys();
    } else if (pendingAutoStartRef.current) {
      pendingAutoStartRef.current = false;
      guidanceStateRef.current = INITIAL_GUIDANCE_STATE;
      setAutoDriving(true);
    }
  }, [boat.armed, clearAllKeys]);

  const xboxReverseOnly = xbox.connected && xbox.reverseTrigger > 0.08 && xbox.forwardTrigger <= 0.08;
  useEffect(() => {
    const wantReverse = (pressedKeys.down && !pressedKeys.up) || xboxReverseOnly;
    if (!boat.armed || !reversePulse || boat.reversing || !wantReverse || !reverseAllowed) {
      setPulseActive(true);
      return;
    }
    let active = true;
    setPulseActive(true);
    let timer: ReturnType<typeof setTimeout>;
    const toggle = () => {
      active = !active;
      setPulseActive(active);
      timer = setTimeout(toggle, active ? 600 : 250);
    };
    timer = setTimeout(toggle, 600);
    return () => clearTimeout(timer);
  }, [boat.armed, boat.reversing, reversePulse, pressedKeys.down, pressedKeys.up, xboxReverseOnly, reverseAllowed]);

  useEffect(() => {
    if (!boat.armed || !boat.status) return;
    const cap = reverseCapability(boat.status);
    const limits = boat.status.limits;
    const fwdPct = Math.min(limits.max_throttle_pct, Math.max(limits.min_throttle_pct, Math.round(forwardPct)));
    const revPct = cap.supported
      ? Math.min(cap.maxThrottlePct, Math.max(cap.minThrottlePct, Math.round(reversePct)))
      : 0;
    const steer = Math.min(35, Math.max(0, Math.round(steerDeg)));

    const keyActive = pressedKeys.up || pressedKeys.down || pressedKeys.left || pressedKeys.right;
    const xboxActive = xbox.connected && xbox.active;
    if (autoDriving && !keyActive && !xboxActive) {
      return;
    }
    if (autoDriving && (keyActive || xboxActive)) {
      pendingAutoStartRef.current = false;
      setAutoDriving(false);
    }
    let throttlePct = 0;
    let rudderDeg = 0;
    if (keyActive) {
      if (pressedKeys.up && !pressedKeys.down) {
        throttlePct = fwdPct;
      } else if (pressedKeys.down && !pressedKeys.up && cap.supported) {
        throttlePct = !reversePulse || pulseActive ? -revPct : 0;
      }

      if (pressedKeys.left && !pressedKeys.right) rudderDeg = steer;
      else if (pressedKeys.right && !pressedKeys.left) rudderDeg = -steer;
    } else if (xboxActive) {
      throttlePct = xbox.throttlePct;
      rudderDeg = xbox.rudderDeg;
    }

    const prev = lastCmdRef.current;
    if (prev && prev.throttlePct === throttlePct && prev.rudderDeg === rudderDeg) {
      return;
    }
    lastCmdRef.current = { throttlePct, rudderDeg };
    boat.apply({ throttle: throttlePct / 100, rudderDeg });
  }, [
    autoDriving,
    boat.armed,
    boat.status,
    boat.apply,
    forwardPct,
    reversePct,
    steerDeg,
    reversePulse,
    pulseActive,
    pressedKeys,
    xbox.connected,
    xbox.active,
    xbox.throttlePct,
    xbox.rudderDeg,
  ]);

  useEffect(() => {
    if (!autoDriving || !boat.armed || !boat.status) return;
    const runStep = () => {
      if (!boat.status) return;
      const limits = boat.status.limits;
      const cap = reverseCapability(boat.status);
      const tel = telemetryRef.current;
      const poseObs =
        tel?.pose && tel.source !== 'waiting' && tel.source !== 'stale'
          ? {
              x_m: tel.pose.x_m,
              y_m: tel.pose.y_m,
              yaw_deg: tel.pose.yaw_deg,
              yaw_rate_dps: tel.pose.yaw_rate_dps,
              vx_mps: tel.velocity_xy_mps?.[0] ?? null,
              vy_mps: tel.velocity_xy_mps?.[1] ?? null,
              speed_mps: tel.pose.speed_mps,
              pose_source: tel.source,
              vision_age_ms: tel.vision_age_ms,
              pos_sigma_m: tel.pos_sigma_m ?? null,
            }
          : camFallbackRef.current.boat;
      const targetObs = tel?.target ?? camFallbackRef.current.target;
      const cruisePct = Math.min(limits.max_throttle_pct, Math.max(limits.min_throttle_pct, Math.round(forwardPct)));
      const out = computeMarineGuidance(
        { boat: poseObs, target: targetObs, nowMs: performance.now() },
        guidanceStateRef.current,
        {
          stopDistM,
          dragTauSec,
          arriveHoldMs: 350,
          kp: kpGain,
          ki: kiGain,
          kd: kdGain,
          pulseMode: guidancePulseMode,
          minForwardPct: limits.min_throttle_pct,
          cruiseForwardPct: cruisePct,
          reverseSupported: cap.supported,
          minReversePct: cap.supported ? cap.minThrottlePct : 70,
        },
      );
      guidanceStateRef.current = out.nextState;
      setGuidanceStatus(out);
      if (out.shouldDisengage) {
        lastCmdRef.current = { throttlePct: 0, rudderDeg: 0 };
        boat.apply({ throttle: 0, rudderDeg: 0 });
        setAutoDriving(false);
        return;
      }
      const prev = lastCmdRef.current;
      if (!prev || prev.throttlePct !== out.throttlePct || prev.rudderDeg !== out.rudderDeg) {
        lastCmdRef.current = { throttlePct: out.throttlePct, rudderDeg: out.rudderDeg };
        boat.apply({ throttle: out.throttlePct / 100, rudderDeg: out.rudderDeg });
      }
    };
    runStep();
    const timerId = setInterval(runStep, 50);
    return () => clearInterval(timerId);
  }, [autoDriving, boat.armed, boat.status, boat.apply, dragTauSec, forwardPct, stopDistM, kpGain, kiGain, kdGain, guidancePulseMode]);

  useEffect(() => {
    const isTextField = (target: EventTarget | null) => {
      if (!(target instanceof HTMLElement)) return false;
      if (target.tagName === 'TEXTAREA' || target.tagName === 'SELECT') return true;
      if (target.tagName === 'INPUT') {
        const inputType = (target as HTMLInputElement).type;
        return inputType === 'number' || inputType === 'text';
      }
      return false;
    };

    const onKeyDown = (event: KeyboardEvent) => {
      if (isTextField(event.target)) return;
      if (event.code === 'Enter') {
        if (event.target instanceof HTMLElement && event.target.tagName === 'BUTTON') return;
        event.preventDefault();
        if (!event.repeat) toggleAutoLaunch();
        return;
      }
      if (!event.ctrlKey && !event.metaKey && !event.altKey && event.code === 'KeyP') {
        event.preventDefault();
        if (!event.repeat) toggleAutoLaunch();
        return;
      }
      if (!boat.armed) return;
      if (event.code === 'Space' || event.code === 'KeyX') {
        event.preventDefault();
        handleEmergencyStop();
        return;
      }
      const key = KEY_MAP[event.code];
      if (!key) return;
      event.preventDefault();
      if (event.repeat) return;
      setKeyState(key, true);
    };

    const onKeyUp = (event: KeyboardEvent) => {
      if (!boat.armed) return;
      const key = KEY_MAP[event.code];
      if (!key) return;
      event.preventDefault();
      setKeyState(key, false);
    };

    const onBlur = () => {
      clearAllKeys();
    };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, [boat.armed, clearAllKeys, handleEmergencyStop, setKeyState, toggleAutoLaunch]);

  const bindDpadPointer = (key: KeyId) => ({
    onPointerDown: (e: ReactPointerEvent<HTMLButtonElement>) => {
      e.preventDefault();
      if (!boat.armed) return;
      if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
      setKeyState(key, true);
    },
    onPointerUp: () => setKeyState(key, false),
    onPointerLeave: () => setKeyState(key, false),
    onPointerCancel: () => setKeyState(key, false),
  });

  const stateBadgeLabel = !boat.connected
    ? boat.status
      ? '응답 유실'
      : '연결 전'
    : boat.armed
      ? '조향 활성'
      : boat.status?.state === 'armed'
        ? '다른 세션 사용 중'
        : boat.status?.state === 'fault'
          ? '장치 오류'
          : '대기';

  const dpadBtnClass = (active: boolean) =>
    `h-20 rounded-xl border-2 flex flex-col items-center justify-center gap-1 font-bold select-none touch-none transition-colors cursor-pointer disabled:cursor-not-allowed disabled:opacity-45 ${
      active
        ? 'border-teal-700 bg-teal-700 text-white shadow-inner'
        : 'border-slate-300 bg-slate-50 text-slate-800 hover:bg-slate-100'
    }`;

  const sentThrottlePct = Math.round(boat.applied.throttle * 100);

  const drivePadSection = (
    <section
      className="rounded-2xl border border-slate-200 bg-white p-5 shadow-sm space-y-4"
      aria-label="화살표 조향 패드"
    >
          <div className="flex flex-wrap items-center justify-between gap-2">
            <h2 className="text-base font-bold text-slate-900">화살표 D-Pad · 키보드 · Xbox 패드</h2>
            <span className="text-xs font-mono text-slate-600" data-testid="drive-setpoint">
              설정: {sentThrottlePct > 0 ? `+${sentThrottlePct}` : sentThrottlePct}% ·{' '}
              {boat.applied.rudderDeg > 0 ? `+${boat.applied.rudderDeg}` : boat.applied.rudderDeg}°
              {boat.reversing ? ' (중립 대기)' : ''}
            </span>
          </div>

          <button
            type="button"
            data-testid="top-pid-seek-btn"
            disabled={(!boat.connected && !boat.armed) || boat.busy}
            onClick={toggleAutoLaunch}
            className={`inline-flex items-center gap-1.5 rounded-lg border px-3.5 py-2 text-sm font-bold cursor-pointer disabled:cursor-not-allowed disabled:opacity-45 ${
              autoDriving
                ? 'border-amber-600 bg-amber-500 text-slate-950 hover:bg-amber-600'
                : 'border-blue-700 bg-blue-700 text-white hover:bg-blue-800'
            }`}
          >
            <Target className="h-4 w-4" />
            <span>{autoDriving ? 'PID 추적 정지 (P)' : 'PID 대상 찾아가기 (P)'}</span>
          </button>
          {!boat.armed && (
            <p className="rounded-xl border border-amber-200 bg-amber-50 px-3.5 py-2 text-xs font-medium text-amber-900">
              상단 '조향 시작'을 누르면 키보드 방향키/WASD와 화살표 버튼이 바로 활성화됩니다.
            </p>
          )}

          {/* 3x3 Tactile Arrow D-Pad */}
          <div className="grid grid-cols-3 gap-3 max-w-[360px] mx-auto pt-1">
            <div aria-hidden="true" />
            <button
              type="button"
              data-testid="dpad-up"
              disabled={!boat.armed}
              className={dpadBtnClass(pressedKeys.up || (xbox.connected && xbox.forwardTrigger > 0.08))}
              {...bindDpadPointer('up')}
            >
              <ArrowUp className="h-6 w-6" />
              <span className="text-xs">전진 (W / RT)</span>
            </button>
            <div aria-hidden="true" />

            <button
              type="button"
              data-testid="dpad-left"
              disabled={!boat.armed}
              className={dpadBtnClass(pressedKeys.left || (xbox.connected && xbox.steerNorm < -0.05))}
              {...bindDpadPointer('left')}
            >
              <ArrowLeft className="h-6 w-6" />
              <span className="text-xs">좌현 (A)</span>
            </button>
            <button
              type="button"
              data-testid="dpad-stop"
              onClick={handleEmergencyStop}
              className="h-20 rounded-xl border-2 border-rose-300 bg-rose-50 text-rose-800 hover:bg-rose-100 flex flex-col items-center justify-center gap-1 font-bold select-none touch-none cursor-pointer"
            >
              <CircleStop className="h-6 w-6" />
              <span className="text-xs">정지 · Space · B</span>
            </button>
            <button
              type="button"
              data-testid="dpad-right"
              disabled={!boat.armed}
              className={dpadBtnClass(pressedKeys.right || (xbox.connected && xbox.steerNorm > 0.05))}
              {...bindDpadPointer('right')}
            >
              <ArrowRight className="h-6 w-6" />
              <span className="text-xs">우현 (D)</span>
            </button>

            <div aria-hidden="true" />
            <button
              type="button"
              data-testid="dpad-down"
              disabled={!boat.armed || !reverseAllowed}
              className={dpadBtnClass(pressedKeys.down || (xbox.connected && xbox.reverseTrigger > 0.08))}
              {...bindDpadPointer('down')}
            >
              <ArrowDown className="h-6 w-6" />
              <span className="text-xs">후진 (S / LT)</span>
            </button>
            <div aria-hidden="true" />
          </div>

          {/* Drive Parameter Inputs */}
          <div className="grid grid-cols-3 gap-2.5 text-xs pt-1">
            <label className="block">
              <span className="text-slate-600 font-medium">전진 %</span>
              <input
                type="number"
                min={1}
                max={100}
                value={forwardPct}
                onChange={(e) => setForwardPct(Number(e.target.value) || 0)}
                className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
              />
            </label>
            <label className="block">
              <span className="text-slate-600 font-medium">후진 %</span>
              <input
                type="number"
                min={1}
                max={100}
                value={reversePct}
                onChange={(e) => setReversePct(Number(e.target.value) || 0)}
                className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
              />
            </label>
            <label className="block">
              <span className="text-slate-600 font-medium">조향각 °</span>
              <input
                type="number"
                min={5}
                max={35}
                value={steerDeg}
                onChange={(e) => setSteerDeg(Number(e.target.value) || 0)}
                className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
              />
            </label>
          </div>

          <label className="flex items-center gap-2 text-xs text-slate-700 cursor-pointer">
            <input
              type="checkbox"
              checked={reversePulse}
              onChange={(e) => setReversePulse(e.target.checked)}
              className="rounded border-slate-300"
            />
            <span>후진 연타(펄스) 모드 (600ms 후진 / 250ms 중립)</span>
          </label>

          {/* Xbox Gamepad Live Telemetry & Mapping Card */}
          <div className="rounded-xl border border-slate-200 bg-slate-50 p-3 space-y-2 text-xs">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <span className="inline-flex items-center gap-1.5 font-bold text-slate-800">
                <Gamepad2 className="h-4 w-4 text-teal-700" />
                Xbox 컨트롤러
              </span>
              <span className="truncate max-w-[230px] font-mono text-[11px] text-slate-600" title={xbox.id || '미연결'}>
                {xbox.connected ? xbox.id : 'USB/블루투스 연결 후 아무 버튼 누름'}
              </span>
            </div>
            {xbox.connected && (
              <div className="grid grid-cols-3 gap-2 font-mono text-[11px]">
                <div className="rounded-lg bg-white border border-slate-200 px-2 py-1">
                  <div className="flex justify-between text-slate-500">
                    <span>RT 전진</span>
                    <strong>{Math.round(xbox.forwardTrigger * 100)}%</strong>
                  </div>
                  <div className="mt-1 h-1.5 w-full rounded bg-slate-200 overflow-hidden">
                    <div
                      className="h-full bg-teal-600 transition-all duration-75"
                      style={{ width: `${Math.round(xbox.forwardTrigger * 100)}%` }}
                    />
                  </div>
                </div>
                <div className="rounded-lg bg-white border border-slate-200 px-2 py-1">
                  <div className="flex justify-between text-slate-500">
                    <span>LT 후진</span>
                    <strong>{Math.round(xbox.reverseTrigger * 100)}%</strong>
                  </div>
                  <div className="mt-1 h-1.5 w-full rounded bg-slate-200 overflow-hidden">
                    <div
                      className="h-full bg-amber-500 transition-all duration-75"
                      style={{ width: `${Math.round(xbox.reverseTrigger * 100)}%` }}
                    />
                  </div>
                </div>
                <div className="rounded-lg bg-white border border-slate-200 px-2 py-1">
                  <div className="flex justify-between text-slate-500">
                    <span>조향</span>
                    <strong>{xbox.rudderDeg > 0 ? `+${xbox.rudderDeg}` : xbox.rudderDeg}°</strong>
                  </div>
                  <div className="relative mt-1 h-1.5 w-full rounded bg-slate-200 overflow-hidden">
                    <div
                      className="absolute top-0 h-full w-2 -translate-x-1/2 rounded bg-blue-600 transition-all duration-75"
                      style={{ left: `${50 + xbox.steerNorm * 50}%` }}
                    />
                  </div>
                </div>
              </div>
            )}
            <p className="text-[11px] text-slate-600">
              RT 전진(비례) · LT 후진(비례) · 왼쪽 스틱/십자키 조향 · A/Menu 조향 시작 · B 비상 정지 · LB/RB 추력 ±5%
            </p>
          </div>

          {/* Footer & Feedback Banners */}
          <div className="flex flex-wrap items-center justify-between gap-2 border-t border-slate-200 pt-3 text-xs text-slate-600">
            <span className="inline-flex items-center gap-1.5 font-semibold text-slate-800">
              <Database className="h-3.5 w-3.5 text-teal-700" />
              데이터셋 축적: <strong>{datasetStatus?.rows ?? 0}</strong>행
            </span>
            <span className="truncate font-mono text-[11px] text-slate-500" title={datasetStatus?.csv_file ?? ''}>
              {datasetStatus?.enabled
                ? datasetStatus.csv_file?.split('/').slice(-2).join('/') ?? '활성'
                : '비활성 (VISIONBOAT_LOG_DIR 미설정)'}
            </span>
          </div>

          {boat.stopConfirmed === true && (
            <p className="rounded-lg bg-teal-50 px-3 py-2 text-xs font-medium text-teal-800">
              정지·중립 응답을 확인했습니다.
            </p>
          )}
          {boat.stopConfirmed === false && (
            <p className="rounded-lg bg-rose-50 px-3 py-2 text-xs font-semibold text-rose-800">
              장치의 정지를 확인하지 못했습니다.
            </p>
          )}
          {boat.error && (
            <p role="alert" className="rounded-lg bg-rose-50 px-3 py-2 text-xs font-medium text-rose-800">
              {boat.error}
            </p>
          )}
        </section>
  );

  const autoGuidanceSection = (
    <section
      className="rounded-2xl border border-slate-200 bg-white p-5 shadow-sm space-y-3.5"
      aria-label="자율 조향 제어"
    >
      <div className="flex flex-wrap items-center justify-between gap-2">
        <h2 className="flex items-center gap-1.5 text-base font-bold text-slate-900">
          <Compass className="h-4 w-4 text-blue-700" />
          PID 대상 찾아가기 (PID + 펄스 추진 + 벽 회피)
        </h2>
        <span
          className={`rounded-full px-2.5 py-0.5 text-xs font-bold ${
            autoDriving
              ? 'bg-blue-100 text-blue-900'
              : guidanceStatus?.phase === 'ARRIVED'
                ? 'bg-emerald-100 text-emerald-900'
                : 'bg-slate-100 text-slate-700'
          }`}
        >
          {autoDriving ? guidanceStatus?.phase ?? 'ACTIVE' : guidanceStatus?.phase ?? 'IDLE'}
        </span>
      </div>

      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex flex-wrap items-center gap-2">
          <button
            type="button"
            data-testid="auto-launch-btn"
            disabled={(!boat.connected && !boat.armed) || Boolean(serverAutopilot?.active)}
            onClick={toggleAutoLaunch}
            className={`inline-flex items-center gap-1.5 rounded-lg border px-3.5 py-2 text-xs font-bold cursor-pointer disabled:opacity-45 ${
              autoDriving
                ? 'border-amber-600 bg-amber-500 text-slate-950 hover:bg-amber-600'
                : 'border-blue-700 bg-blue-700 text-white hover:bg-blue-800'
            }`}
          >
            <Play className="h-3.5 w-3.5" />
            <span>{autoDriving ? 'PID 추적 정지 (Enter / P)' : 'PID 대상 찾아가기 (Enter / P)'}</span>
          </button>
          <button
            type="button"
            data-testid="server-autopilot-btn"
            disabled={!boat.connected && !serverAutopilot?.active}
            onClick={() => void toggleServerAutopilot()}
            className={`inline-flex items-center gap-1.5 rounded-lg border px-3 py-2 text-xs font-bold cursor-pointer disabled:opacity-45 ${
              serverAutopilot?.active
                ? 'border-rose-700 bg-rose-600 text-white hover:bg-rose-700'
                : 'border-teal-700 bg-teal-700 text-white hover:bg-teal-800'
            }`}
          >
            <Play className="h-3.5 w-3.5" />
            <span>{serverAutopilot?.active ? `서버 20Hz 정지 (${serverAutopilot.phase})` : '서버 20Hz 저지연 자동 구조'}</span>
          </button>
        </div>
        <p className="text-[11px] text-slate-600">
          수동 방향키/스틱 조작 시 자율 모드는 <strong>즉시 해제</strong>됩니다.
        </p>
      </div>

      <div className="rounded-xl border border-slate-200 bg-slate-50 p-3 text-xs space-y-1.5">
        <div className="flex flex-wrap items-center justify-between gap-2 font-mono text-[11px]">
          <span>
            거리 <strong>{guidanceStatus?.distanceM !== null && guidanceStatus?.distanceM !== undefined ? `${guidanceStatus.distanceM.toFixed(2)}m` : '—'}</strong>
            {' '}(여유 <strong>{guidanceStatus?.remainingDistM !== null && guidanceStatus?.remainingDistM !== undefined ? `${guidanceStatus.remainingDistM.toFixed(2)}m` : '—'}</strong>)
          </span>
          <span>
            접근속도 <strong>{guidanceStatus ? `${guidanceStatus.closingSpeedMps.toFixed(2)}m/s` : '—'}</strong>
            {' · '}예측활주 <strong>{guidanceStatus ? `${guidanceStatus.coastDistM.toFixed(2)}m` : '—'}</strong>
          </span>
          <span>
            헤딩 오차 <strong>{guidanceStatus?.headingErrDeg !== null && guidanceStatus?.headingErrDeg !== undefined ? `${guidanceStatus.headingErrDeg >= 0 ? '+' : ''}${guidanceStatus.headingErrDeg.toFixed(0)}°` : '—'}</strong>
          </span>
          <span>
            듀티 <strong>{guidanceStatus ? `${Math.round(guidanceStatus.dutyRatio * 100)}%` : '—'}</strong>
          </span>
        </div>
        {serverAutopilot?.active && serverAutopilot.last_output?.reason && (
          <p className="font-mono text-[11px] font-semibold text-teal-800">
            [서버 20Hz] {serverAutopilot.phase}: {serverAutopilot.last_output.reason}
          </p>
        )}
        {serverAutopilot?.error && (
          <p className="text-[11px] font-semibold text-rose-700">서버 자율주행 오류: {serverAutopilot.error}</p>
        )}
        <div className="flex flex-wrap items-center justify-between gap-2 font-mono text-[11px] text-slate-600">
          <span>
            PID 항{' '}
            <strong>
              {guidanceStatus
                ? `P ${guidanceStatus.pidTerms.p >= 0 ? '+' : ''}${guidanceStatus.pidTerms.p.toFixed(1)}° · I ${guidanceStatus.pidTerms.i >= 0 ? '+' : ''}${guidanceStatus.pidTerms.i.toFixed(1)}° · D ${guidanceStatus.pidTerms.d >= 0 ? '+' : ''}${guidanceStatus.pidTerms.d.toFixed(1)}°`
                : '—'}
            </strong>
          </span>
          <span>
            출력 타각{' '}
            <strong>
              {guidanceStatus ? `${guidanceStatus.rudderDeg > 0 ? '+' : ''}${guidanceStatus.rudderDeg}°` : '—'}
            </strong>
          </span>
        </div>
        <p className="text-[11px] font-medium text-slate-700">
          {guidanceStatus?.reason ?? '피구조자·보트 검출 시 P 또는 Enter로 출발합니다.'}
        </p>
      </div>

      <div className="grid grid-cols-2 sm:grid-cols-5 gap-2.5 text-xs">
        <label className="block">
          <span className="text-slate-600 font-medium">안전 정지거리 (선체 포함 m)</span>
          <input
            type="number"
            step={0.02}
            min={0.08}
            max={0.45}
            value={stopDistM}
            onChange={(e) => setStopDistM(Math.max(0.08, Math.min(0.45, Number(e.target.value) || 0.24)))}
            className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
          />
        </label>
        <label className="block">
          <span className="text-slate-600 font-medium">항력 시정수 τ (s)</span>
          <input
            type="number"
            step={0.05}
            min={0.15}
            max={2.5}
            value={dragTauSec}
            onChange={(e) => setDragTauSec(Math.max(0.15, Math.min(2.5, Number(e.target.value) || 0.55)))}
            className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
          />
        </label>
        <label className="block">
          <span className="text-slate-600 font-medium">P 게인 (Kp)</span>
          <input
            type="number"
            step={0.05}
            min={0.2}
            max={2.0}
            value={kpGain}
            onChange={(e) => setKpGain(Math.max(0.2, Math.min(2.0, Number(e.target.value) || 0.85)))}
            className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
          />
        </label>
        <label className="block">
          <span className="text-slate-600 font-medium">I 적분 (Ki)</span>
          <input
            type="number"
            step={0.02}
            min={0}
            max={0.5}
            value={kiGain}
            onChange={(e) => setKiGain(Math.max(0, Math.min(0.5, Number(e.target.value) || 0)))}
            className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
          />
        </label>
        <label className="block">
          <span className="text-slate-600 font-medium">D 제동 (Kd)</span>
          <input
            type="number"
            step={0.02}
            min={0}
            max={0.6}
            value={kdGain}
            onChange={(e) => setKdGain(Math.max(0, Math.min(0.6, Number(e.target.value) || 0)))}
            className="mt-1 w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 font-mono"
          />
        </label>
      </div>

      <div className="flex flex-wrap items-center justify-between gap-2 text-xs">
        <button
          type="button"
          onClick={() => void identifyDragTau()}
          className="rounded-lg border border-indigo-300 bg-indigo-50 px-2.5 py-1 font-semibold text-indigo-800 hover:bg-indigo-100 cursor-pointer"
        >
          실측 항력 동정 (τ)
        </button>
        {dragIdentifyNote && <span className="text-[11px] font-mono text-slate-600">{dragIdentifyNote}</span>}
      </div>

      <label className="flex items-center gap-2 text-xs text-slate-700 cursor-pointer">
        <input
          type="checkbox"
          checked={guidancePulseMode}
          onChange={(e) => setGuidancePulseMode(e.target.checked)}
          className="rounded border-slate-300"
        />
        <span>근접/선회 시 펄스 추진 (최소 추력 70% 제약 대응·저속 정밀 제어)</span>
      </label>

      <div className="flex items-start gap-1.5 rounded-lg bg-blue-50/70 px-3 py-2 text-[11px] text-blue-950">
        <ShieldAlert className="h-3.5 w-3.5 shrink-0 mt-0.5 text-blue-700" />
        <span>
          <strong>수조(지름 120cm) 벽 보호:</strong> r ≥ 0.43m 내측 조향 유도 · r ≥ 0.50m 정면 접근 시 자동 후진 탈출 · 관측 1.5초 유실 시 정지
        </span>
      </div>
    </section>
  );

  return (
    <div data-drive-dashboard className="mx-auto w-full max-w-[1680px] p-4 sm:p-5 space-y-4">
      {/* Top Status & Action Bar */}
      <section
        className="flex flex-wrap items-center justify-between gap-3 rounded-2xl border border-slate-200 bg-white px-5 py-3 shadow-sm"
        aria-label="화살표 조향 상태 표시줄"
      >
        <div className="flex flex-wrap items-center gap-2.5">
          <Gamepad2 className="h-5 w-5 text-teal-700 shrink-0" />
          <h1 className="text-lg font-bold text-slate-900">화살표 조향 · 3D 전체보기</h1>
          <span
            data-testid="drive-mode-badge"
            className={`rounded-full px-3 py-1 text-xs font-semibold ${
              boat.connection?.mode === 'esp32'
                ? 'bg-orange-50 text-orange-800'
                : 'bg-teal-50 text-teal-800'
            }`}
          >
            {boat.connection
              ? boat.connection.mode === 'esp32'
                ? 'ESP32 실물 장치'
                : '보트 모의 장치'
              : 'API 확인 중'}
          </span>
          <span
            data-testid="drive-state-badge"
            className={`rounded-full px-3 py-1 text-xs font-semibold ${
              boat.recovering
                ? 'bg-amber-100 text-amber-900 animate-pulse'
                : boat.armed
                  ? 'bg-emerald-50 text-emerald-800'
                  : boat.connected
                    ? 'bg-slate-100 text-slate-700'
                    : 'bg-amber-50 text-amber-800'
            }`}
          >
            {boat.recovering ? `통신 복구 중 (#${boat.reconnectAttempts})` : stateBadgeLabel}
          </span>
          <label className="inline-flex items-center gap-1.5 text-xs text-slate-700 cursor-pointer">
            <input
              type="checkbox"
              checked={autoRecoverEnabled}
              onChange={(e) => setAutoRecoverEnabled(e.target.checked)}
              className="rounded border-slate-300"
            />
            <span>통신 자동 복구</span>
          </label>
          <span
            data-testid="xbox-status-badge"
            className={`rounded-full px-3 py-1 text-xs font-semibold ${
              xbox.connected ? 'bg-emerald-50 text-emerald-800' : 'bg-slate-100 text-slate-500'
            }`}
          >
            {xbox.connected ? 'Xbox 연결됨' : 'Xbox 미연결'}
          </span>
        </div>

        <div className="flex flex-wrap items-center gap-2">
          <div className="flex flex-wrap items-center gap-1.5 text-xs font-mono">
            <span className="rounded-lg bg-slate-100 px-2.5 py-1.5 text-slate-700">
              추력 <strong>{output ? `${output.throttle_pct > 0 ? '+' : ''}${output.throttle_pct}%` : '—'}</strong>
            </span>
            <span className="rounded-lg bg-slate-100 px-2.5 py-1.5 text-slate-700">
              조향 <strong>{output ? `${output.steering >= 0 ? '+' : ''}${output.steering.toFixed(2)}` : '—'}</strong>
            </span>
            <span data-testid="drive-ack" className="rounded-lg bg-slate-100 px-2.5 py-1.5 text-slate-700">
              ACK <strong>{boat.ack ? `SEQ ${boat.ack.seq}` : '—'}</strong>
            </span>
            <span className="inline-flex items-center gap-1 rounded-lg bg-teal-50 px-2.5 py-1.5 text-teal-800">
              <Database className="h-3.5 w-3.5" />
              <span>current_state</span>
              <strong data-testid="drive-dataset-rows">{datasetStatus?.rows ?? 0}</strong>행
            </span>
            <span
              data-testid="drive-pose-source"
              className={`rounded-lg px-2.5 py-1.5 ${
                telemetry?.source === 'imu_fallback'
                  ? 'bg-amber-50 text-amber-800 font-semibold'
                  : 'bg-slate-100 text-slate-700'
              }`}
            >
              {telemetry ? POSE_SOURCE_LABELS[telemetry.source] : '위치 대기'}{' '}
              {telemetry?.pose
                ? `(${telemetry.pose.x_m.toFixed(2)}, ${telemetry.pose.y_m.toFixed(2)})m ${telemetry.pose.yaw_deg.toFixed(0)}°`
                : ''}
            </span>
          </div>

          {!boat.connected && !boat.recovering && !boat.busy && (
            <button
              type="button"
              onClick={() => void boat.connect()}
              className="inline-flex items-center gap-1 rounded-lg border border-amber-400 bg-amber-50 px-3 py-2 text-xs font-semibold text-amber-900 hover:bg-amber-100 cursor-pointer"
            >
              <RefreshCw className="h-3.5 w-3.5" />
              <span>재연결</span>
            </button>
          )}
          <button
            type="button"
            data-testid="top-pid-seek-btn"
            disabled={(!boat.connected && !boat.armed) || boat.busy}
            onClick={toggleAutoLaunch}
            className={`inline-flex items-center gap-1.5 rounded-lg border px-3.5 py-2 text-sm font-bold cursor-pointer disabled:cursor-not-allowed disabled:opacity-45 ${
              autoDriving
                ? 'border-amber-600 bg-amber-500 text-slate-950 hover:bg-amber-600'
                : 'border-blue-700 bg-blue-700 text-white hover:bg-blue-800'
            }`}
          >
            <Target className="h-4 w-4" />
            <span>{autoDriving ? 'PID 추적 정지 (P)' : 'PID 대상 찾아가기 (P)'}</span>
          </button>
          {!boat.armed && (
            <button
              type="button"
              data-testid="drive-start-btn"
              disabled={boat.busy}
              onClick={handleStartDrive}
              className="inline-flex items-center gap-1.5 rounded-lg border border-teal-700 bg-teal-700 px-3.5 py-2 text-sm font-semibold text-white hover:bg-teal-800 disabled:cursor-not-allowed disabled:opacity-45 cursor-pointer"
            >
              <Play className="h-4 w-4" />
              <span>조향 시작</span>
            </button>
          )}
          <button
            type="button"
            data-testid="drive-estop-btn"
            disabled={!boat.connection?.configured}
            onClick={handleEmergencyStop}
            className="inline-flex items-center gap-1.5 rounded-lg border border-rose-300 bg-rose-50 px-3.5 py-2 text-sm font-semibold text-rose-800 hover:bg-rose-100 disabled:cursor-not-allowed disabled:opacity-45 cursor-pointer"
          >
            <CircleStop className="h-4 w-4" />
            <span>비상 정지</span>
          </button>
        </div>
      </section>

      {scene3d ? (
        scene3dExpanded ? (
          <>
            <div className="h-[70vh] min-h-[520px]">{scene3d}</div>
            <div className="grid lg:grid-cols-2 gap-4 items-start">
              <CameraYoloPanel compact />
              <div className="space-y-4">
                {drivePadSection}
                {autoGuidanceSection}
              </div>
            </div>
          </>
        ) : (
          <>
            <div className="grid lg:grid-cols-2 gap-4 items-stretch">
              <CameraYoloPanel compact />
              {scene3d}
            </div>
            <div className="grid lg:grid-cols-[1.15fr_0.85fr] gap-4 items-start">
              {drivePadSection}
              {autoGuidanceSection}
            </div>
          </>
        )
      ) : (
        <div className="grid lg:grid-cols-[1.2fr_0.8fr] gap-5 items-start">
          <CameraYoloPanel />
          <div className="space-y-4">
            {drivePadSection}
            {autoGuidanceSection}
          </div>
        </div>
      )}
    </div>
  );
}
