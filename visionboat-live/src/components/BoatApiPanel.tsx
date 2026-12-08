import { useEffect, useRef, useState } from 'react';
import { Cable, CircleStop, Database, Keyboard, Radio, Send, ShieldCheck } from 'lucide-react';
import { actuatorsToOutput, imuFreshness, reverseCapability } from '../api/boatApi';
import { useBoatApi } from '../hooks/useBoatApi';
import { usePanTiltApi } from '../hooks/usePanTiltApi';
import { CameraYoloPanel } from './CameraYoloPanel';
import { LivePoolMap } from './LivePoolMap';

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

const button = 'rounded-lg border border-slate-200 bg-white px-3.5 py-2 text-sm font-semibold text-slate-700 hover:bg-slate-50 disabled:cursor-not-allowed disabled:opacity-40';
const primary = `${button} !border-teal-700 !bg-teal-700 !text-white hover:!bg-teal-800`;
const card = 'rounded-2xl border border-slate-200 bg-white p-5 shadow-sm';
const fmt = (value: number | null | undefined, digits = 2) => value == null ? '—' : value.toFixed(digits);

export function BoatApiPanel() {
  const boat = useBoatApi({ autoConnect: true });
  const pan = usePanTiltApi();
  const [draftThrottle, setDraftThrottle] = useState(0);
  const [draftRudder, setDraftRudder] = useState(0);
  const [panDraft, setPanDraft] = useState(90);
  const [tiltDraft, setTiltDraft] = useState(90);
  const [clock, setClock] = useState(() => ({ wall: Date.now(), monotonic: performance.now() }));
  const [mockError, setMockError] = useState('');
  const [datasetStatus, setDatasetStatus] = useState<DatasetStatus | null>(null);
  const [kbEnabled, setKbEnabled] = useState(false);
  const [kbForwardPct, setKbForwardPct] = useState(70);
  const [kbReversePct, setKbReversePct] = useState(30);
  const [kbSteerDeg, setKbSteerDeg] = useState(30);
  const [reversePulse, setReversePulse] = useState(true);
  const [pulseActive, setPulseActive] = useState(true);
  const [pressedKeys, setPressedKeys] = useState<Record<KeyId, boolean>>({ up: false, down: false, left: false, right: false });
  const pressedRef = useRef<Record<KeyId, boolean>>({ up: false, down: false, left: false, right: false });
  const lastKbCmdRef = useRef<{ throttlePct: number; rudderDeg: number } | null>(null);

  useEffect(() => {
    const timer = setInterval(() => setClock({ wall: Date.now(), monotonic: performance.now() }), 100);
    return () => clearInterval(timer);
  }, []);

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
        if (!lifecycle.signal.aborted) timer = setTimeout(() => void pollDataset(), 800);
      }
    }
    void pollDataset();
    return () => { lifecycle.abort(); clearTimeout(timer); };
  }, []);
  const capability = boat.status ? reverseCapability(boat.status) : null;
  const age = boat.receivedAt ? Math.max(0, clock.wall - boat.receivedAt) : null;
  const imu = imuFreshness(boat.status?.imu ?? null, age ?? Infinity);
  const output = boat.connected && age !== null && age < 1000 ? boat.status?.output : null;
  const reverseAllowed = Boolean(capability?.supported);

  useEffect(() => {
    if (!boat.armed && kbEnabled) {
      setKbEnabled(false);
    }
    if (!boat.armed || !kbEnabled) {
      lastKbCmdRef.current = null;
    }
    if (!boat.armed) {
      const cleared = { up: false, down: false, left: false, right: false };
      pressedRef.current = cleared;
      setPressedKeys(cleared);
    }
  }, [boat.armed, kbEnabled]);

  useEffect(() => {
    if (!kbEnabled || !boat.armed || !reversePulse || !pressedKeys.down || pressedKeys.up || !reverseAllowed) {
      setPulseActive(true);
      return;
    }
    let active = true;
    setPulseActive(true);
    let timer: ReturnType<typeof setTimeout>;
    const toggle = () => {
      active = !active;
      setPulseActive(active);
      timer = setTimeout(toggle, active ? 300 : 250);
    };
    timer = setTimeout(toggle, 300);
    return () => clearTimeout(timer);
  }, [kbEnabled, boat.armed, reversePulse, pressedKeys.down, pressedKeys.up, reverseAllowed]);

  useEffect(() => {
    if (!kbEnabled || !boat.armed || !boat.status) return;
    const cap = reverseCapability(boat.status);
    const limits = boat.status.limits;
    const fwdPct = Math.min(limits.max_throttle_pct, Math.max(limits.min_throttle_pct, Math.round(kbForwardPct)));
    const revPct = cap.supported
      ? Math.min(cap.maxThrottlePct, Math.max(cap.minThrottlePct, Math.round(kbReversePct)))
      : 0;
    const steer = Math.min(35, Math.max(0, Math.round(kbSteerDeg)));

    let throttlePct = 0;
    if (pressedKeys.up && !pressedKeys.down) {
      throttlePct = fwdPct;
    } else if (pressedKeys.down && !pressedKeys.up && cap.supported) {
      throttlePct = (!reversePulse || pulseActive) ? -revPct : 0;
    }

    let rudderDeg = 0;
    if (pressedKeys.left && !pressedKeys.right) rudderDeg = steer;
    else if (pressedKeys.right && !pressedKeys.left) rudderDeg = -steer;

    const prev = lastKbCmdRef.current;
    if (prev && prev.throttlePct === throttlePct && prev.rudderDeg === rudderDeg) {
      return;
    }
    lastKbCmdRef.current = { throttlePct, rudderDeg };
    setDraftThrottle(throttlePct);
    setDraftRudder(rudderDeg);
    boat.apply({ throttle: throttlePct / 100, rudderDeg });
  }, [
    kbEnabled,
    boat.armed,
    boat.status,
    boat.apply,
    kbForwardPct,
    kbReversePct,
    kbSteerDeg,
    reversePulse,
    pulseActive,
    pressedKeys,
  ]);

  useEffect(() => {
    if (!kbEnabled || !boat.armed) return;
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
      if (event.code === 'Space' || event.code === 'KeyX') {
        event.preventDefault();
        const cleared = { up: false, down: false, left: false, right: false };
        pressedRef.current = cleared;
        setPressedKeys(cleared);
        setKbEnabled(false);
        void boat.stop();
        return;
      }
      const key = KEY_MAP[event.code];
      if (!key) return;
      event.preventDefault();
      if (event.repeat || pressedRef.current[key]) return;
      const next = { ...pressedRef.current, [key]: true };
      pressedRef.current = next;
      setPressedKeys(next);
    };

    const onKeyUp = (event: KeyboardEvent) => {
      const key = KEY_MAP[event.code];
      if (!key) return;
      event.preventDefault();
      if (!pressedRef.current[key]) return;
      const next = { ...pressedRef.current, [key]: false };
      pressedRef.current = next;
      setPressedKeys(next);
    };

    const onBlur = () => {
      const cleared = { up: false, down: false, left: false, right: false };
      pressedRef.current = cleared;
      setPressedKeys(cleared);
      setKbEnabled(false);
    };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, [kbEnabled, boat.armed, boat.stop]);
  let invalidCommand = '';
  if (boat.status) {
    try { actuatorsToOutput({ throttle: draftThrottle / 100, rudderDeg: draftRudder }, boat.status.limits, 35, boat.status.api_version); }
    catch (err) { invalidCommand = err instanceof Error ? err.message : '명령 범위를 확인해줘.'; }
  }
  const setMockConnection = async (connected: boolean) => {
    try {
      const response = await fetch('/api/mock/link', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ connected }), signal: AbortSignal.timeout(1000) });
      if (!response.ok) throw new Error('모의 통신 상태 변경 실패');
      setMockError('');
    } catch (err) { setMockError(err instanceof Error ? err.message : '요청 실패'); }
  };
  const statusLabel = !boat.connected ? boat.status ? '응답 유실' : '연결 전' : boat.armed ? '세션 제어 중' : boat.status?.state === 'armed' ? '다른 세션 사용 중' : boat.status?.state === 'fault' ? '장치 오류' : boat.connected ? '정지' : '연결 전';

  return (
    <div data-api-panel className="mx-auto w-full max-w-[1440px] p-4 sm:p-6 space-y-5">
      <section className="flex flex-wrap items-center justify-between gap-3 rounded-2xl border border-slate-200 bg-white px-5 py-3 shadow-sm" aria-label="API 연결 상태">
        <div>
          <div className="flex items-center gap-2"><Cable className="h-5 w-5 text-teal-700" /><h1 className="text-lg font-bold">보트 · 팬틸트 API 연결</h1></div>
          <p className="text-xs text-slate-600 mt-1">장치 응답과 카메라 관측 · 다른 탭은 시뮬레이션</p>
        </div>
        <div className="flex items-center gap-2 flex-wrap">
          <span data-testid="api-source" className={`rounded-full px-3 py-1.5 text-sm font-semibold ${boat.connection?.mode === 'esp32' ? 'bg-orange-50 text-orange-800' : 'bg-teal-50 text-teal-800'}`}>
            {boat.connection ? boat.connection.mode === 'mock' ? '보트 모의 장치' : 'ESP32 실물 장치' : 'API 서버 확인 중'}
          </span>
          <span className="rounded-full bg-blue-50 text-blue-800 px-3 py-1.5 text-sm">팬틸트 {!boat.connection ? '확인 중' : boat.connection.pantilt_mode === 'mock' ? '모의 장치' : '실물 Pi'}</span>
          <button type="button" className={`${button} !border-rose-300 !bg-rose-50 !text-rose-800`} disabled={!boat.connection?.configured} onClick={() => void boat.stop()}><span className="inline-flex gap-1.5 items-center"><CircleStop className="h-4 w-4" />보트 정지</span></button>
        </div>
      </section>

      <div className="grid grid-cols-2 lg:grid-cols-4 gap-3">
        {[
          ['장치 상태', statusLabel],
          ['응답 추력', output ? `${output.throttle_pct > 0 ? '+' : ''}${output.throttle_pct}%` : '—'],
          ['응답 조향', output ? `${output.steering >= 0 ? '+' : ''}${output.steering.toFixed(2)}` : '—'],
          ['마지막 ACK', boat.ack ? `SEQ ${boat.ack.seq}` : '—'],
        ].map(([label, value]) => <div key={label} className={card}><p className="text-xs text-slate-500 mb-1">{label}</p><strong data-testid={label === '장치 상태' ? 'api-state' : label === '마지막 ACK' ? 'api-ack' : undefined} className="text-xl font-semibold tabular-nums">{value}</strong></div>)}
      </div>

      <CameraYoloPanel />

      <LivePoolMap now={clock.monotonic} />

      <div className="grid lg:grid-cols-2 gap-5">
        <section className={card} aria-label="보트 API 명령">
          <h2 className="text-base font-bold mb-4 flex items-center gap-2"><Radio className="w-4 h-4 text-teal-700" />추진 모터 · 방향타</h2>
          <div className="flex flex-wrap gap-2 mb-5">
            <button type="button" className={button} disabled={boat.busy || boat.armed} onClick={() => void boat.connect()}>장치 상태 연결</button>
            <button type="button" className={primary} disabled={!boat.connected || boat.busy || boat.armed || boat.status?.state !== 'stopped'} onClick={() => { setDraftThrottle(0); setDraftRudder(0); void boat.arm(); }}>세션 시작</button>
          </div>
          <div className="space-y-5">
            <div>
              <div className="flex justify-between text-sm mb-2"><label htmlFor="api-throttle">요청 추력 · 음수 후진 / 양수 전진</label><output className="font-mono font-bold">{draftThrottle}%</output></div>
              <input id="api-throttle" className="lab-slider w-full" type="range" min={capability?.supported ? -capability.maxThrottlePct : 0} max={boat.status?.limits.max_throttle_pct ?? 100} value={draftThrottle} step={1} disabled={!boat.connected || boat.busy} onChange={event => setDraftThrottle(Number(event.target.value))} />
              <p className="text-xs text-slate-500 mt-2">정지 0% · 전진 {boat.status ? `${boat.status.limits.min_throttle_pct}~${boat.status.limits.max_throttle_pct}%` : '장치 조회 후 표시'} · 후진 {capability?.supported ? `${capability.minThrottlePct}~${capability.maxThrottlePct}%` : '장치가 지원을 보고하지 않음'}</p>
            </div>
            <div>
              <div className="flex justify-between text-sm mb-2"><label htmlFor="api-rudder">요청 방향타 · 좌현 + / 우현 −</label><output className="font-mono font-bold">{draftRudder}°</output></div>
              <input id="api-rudder" className="lab-slider w-full" type="range" min={-35} max={35} value={draftRudder} disabled={!boat.connected || boat.busy} onChange={event => setDraftRudder(Number(event.target.value))} />
            </div>
            <button type="button" className={primary} disabled={!boat.armed || boat.busy || boat.reversing || !!invalidCommand} onClick={() => boat.apply({ throttle: draftThrottle / 100, rudderDeg: draftRudder })}><span className="inline-flex gap-1.5 items-center"><Send className="w-4 h-4" />명령 적용</span></button>
            <p className="text-sm text-slate-600" data-testid="api-setpoint">전송 설정: {Math.round(boat.applied.throttle * 100)}% · {boat.applied.rudderDeg}°{boat.reversing ? ' · 중립 ACK 후 방향 전환 대기' : ''}</p>
            {invalidCommand && <p role="status" className="text-sm text-amber-800">{invalidCommand}</p>}
          </div>

          <div className="mt-5 rounded-xl border border-slate-200 bg-slate-50 p-4 space-y-3" aria-label="키보드 조향">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <div className="flex items-center gap-2">
                <Keyboard className="h-4 w-4 text-teal-700" />
                <span className="text-sm font-bold text-slate-900">키보드 조향 (WASD / 방향키)</span>
              </div>
              <button
                type="button"
                data-testid="keyboard-toggle"
                disabled={!boat.armed}
                onClick={() => {
                  if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
                  setKbEnabled((prev) => !prev);
                }}
                className={kbEnabled ? `${primary} !py-1.5 !text-xs` : `${button} !py-1.5 !text-xs`}
              >
                {kbEnabled ? '키보드 조향 끄기' : '키보드 조향 켜기'}
              </button>
            </div>
            <div className="flex flex-wrap items-center gap-1.5 text-xs font-mono">
              {[
                { id: 'up' as const, label: 'W/↑ 전진' },
                { id: 'left' as const, label: 'A/← 좌현' },
                { id: 'down' as const, label: 'S/↓ 후진' },
                { id: 'right' as const, label: 'D/→ 우현' },
              ].map((item) => (
                <span
                  key={item.id}
                  className={`rounded-md border px-2 py-1 font-semibold ${
                    pressedKeys[item.id]
                      ? 'border-teal-700 bg-teal-700 text-white'
                      : 'border-slate-300 bg-white text-slate-600'
                  }`}
                >
                  {item.label}
                </span>
              ))}
              <span className="rounded-md border border-rose-200 bg-rose-50 px-2 py-1 font-semibold text-rose-800">
                Space/X 정지
              </span>
            </div>
            <div className="grid grid-cols-3 gap-2 text-xs">
              <label className="block">
                <span className="text-slate-600">전진 %</span>
                <input
                  type="number"
                  min={1}
                  max={100}
                  value={kbForwardPct}
                  onChange={(e) => setKbForwardPct(Number(e.target.value) || 0)}
                  className="mt-1 w-full rounded-md border border-slate-300 bg-white px-2 py-1 font-mono"
                />
              </label>
              <label className="block">
                <span className="text-slate-600">후진 %</span>
                <input
                  type="number"
                  min={1}
                  max={100}
                  value={kbReversePct}
                  onChange={(e) => setKbReversePct(Number(e.target.value) || 0)}
                  className="mt-1 w-full rounded-md border border-slate-300 bg-white px-2 py-1 font-mono"
                />
              </label>
              <label className="block">
                <span className="text-slate-600">조향각 °</span>
                <input
                  type="number"
                  min={5}
                  max={35}
                  value={kbSteerDeg}
                  onChange={(e) => setKbSteerDeg(Number(e.target.value) || 0)}
                  className="mt-1 w-full rounded-md border border-slate-300 bg-white px-2 py-1 font-mono"
                />
              </label>
            </div>
            <label className="flex items-center gap-2 text-xs text-slate-700">
              <input
                type="checkbox"
                checked={reversePulse}
                onChange={(e) => setReversePulse(e.target.checked)}
                className="rounded border-slate-300"
              />
              <span>후진 연타(펄스) 모드 — S/↓ 누르는 동안 300ms 후진 / 250ms 중립 반복</span>
            </label>
            <div className="flex flex-wrap items-center justify-between gap-2 border-t border-slate-200 pt-2.5 text-xs text-slate-600">
              <span className="inline-flex items-center gap-1.5 font-semibold text-slate-800">
                <Database className="h-3.5 w-3.5 text-teal-700" />
                노트북 current_state 축적:{' '}
                <strong data-testid="dataset-rows">{datasetStatus?.rows ?? 0}</strong>행
              </span>
              <span className="truncate font-mono text-[11px] text-slate-500" title={datasetStatus?.csv_file ?? ''}>
                {datasetStatus?.enabled ? (datasetStatus.csv_file?.split('/').slice(-2).join('/') ?? '활성') : '비활성 (VISIONBOAT_LOG_DIR 미설정)'}
              </span>
            </div>
          </div>
          <div className="mt-5 rounded-xl bg-slate-50 p-3 text-xs text-slate-600 space-y-1">
            <p>시작 시 추력 0%로 대기합니다. 명령 적용 후 ACK를 확인하며 최대 10Hz로 갱신합니다.</p>
            <p>방향 전환 중립 대기: {capability?.supported ? `${capability.directionChangeDelayMs}ms` : '후진 미지원'} · 장치 watchdog: {boat.status?.limits.watchdog_ms ?? '—'}ms</p>
            <p>화면 이탈·포커스 해제·통신 오류 시 전송을 중단하고 정지를 요청합니다.</p>
          </div>
          {boat.stopConfirmed === true && <p className="mt-3 text-sm text-teal-700">정지·중립 응답을 확인했습니다.</p>}
          {boat.stopConfirmed === false && <p className="mt-3 text-sm font-semibold text-rose-700">장치의 정지를 확인하지 못했습니다.</p>}
          {boat.error && <p role="alert" className="mt-3 text-sm text-rose-700">{boat.error}</p>}
        </section>

        <section className={card} aria-label="팬틸트 API 명령">
          <h2 className="text-base font-bold mb-2">팬틸트 서보 명령</h2>
          <p className="text-sm text-slate-500 mb-4">가상 카메라 각도와 별도로 조작합니다. 응답각은 명령값이며 기계각 센서 측정값이 아닙니다.</p>
          <div className="flex flex-wrap gap-2 mb-5">
            <button type="button" className={button} disabled={pan.busy || pan.connected || !boat.connection?.pantilt_configured} onClick={() => void pan.connect()}>팬틸트 연결</button>
            <button type="button" className={button} disabled={pan.busy || !pan.connected} onClick={() => void pan.release()}>PWM 해제</button>
          </div>
          {[{ id: 'api-pan', label: '팬 명령각', value: panDraft, min: pan.status?.limits.pan_min_deg ?? 65, max: pan.status?.limits.pan_max_deg ?? 135, set: setPanDraft }, { id: 'api-tilt', label: '틸트 명령각', value: tiltDraft, min: pan.status?.limits.tilt_min_deg ?? 0, max: pan.status?.limits.tilt_max_deg ?? 180, set: setTiltDraft }].map(item => <div key={item.id} className="mb-5"><div className="flex justify-between text-sm mb-2"><label htmlFor={item.id}>{item.label}</label><output className="font-mono font-bold">{item.value}°</output></div><input type="range" id={item.id} className="lab-slider w-full" min={item.min} max={item.max} step={1} value={item.value} disabled={!pan.connected || pan.busy} onChange={event => item.set(Number(event.target.value))} /><p className="text-xs text-slate-500 mt-2">장치 허용 범위 {item.min}~{item.max}°</p></div>)}
          <button type="button" className={primary} disabled={!pan.connected || pan.busy} onClick={() => pan.apply(panDraft, tiltDraft)}>서보 명령 적용</button>
          <dl className="grid grid-cols-2 gap-3 mt-5 rounded-xl bg-blue-50 p-4"><div><dt className="text-xs text-blue-700">응답 팬 명령각</dt><dd className="text-xl font-mono">{fmt(pan.status?.pan_deg, 1)}°</dd></div><div><dt className="text-xs text-blue-700">응답 틸트 명령각</dt><dd className="text-xl font-mono">{fmt(pan.status?.tilt_deg, 1)}°</dd></div></dl>
          <p className="text-xs text-slate-500 mt-3">{pan.sending ? '명령 유지 중 · 650ms마다 갱신' : pan.connected ? '연결됨 · PWM 명령 대기' : '연결 전 또는 PWM 해제 상태'}</p>
          {pan.error && <p role="alert" className="mt-3 text-sm text-rose-700">{pan.error}</p>}
        </section>
      </div>

      <section className={card} aria-label="API 원시 IMU">
        <div className="flex items-center justify-between gap-3 mb-4"><h2 className="text-base font-bold">장치 응답 9축 IMU</h2><span className="text-xs text-slate-500">응답 경과 {age === null ? '—' : `${Math.floor(age)}ms`} · 200ms 유효 기준</span></div>
        <div className="overflow-auto"><table className="w-full text-sm text-right"><thead className="bg-slate-50 text-slate-500"><tr><th className="text-left px-3 py-2">센서</th><th className="px-3 py-2">X</th><th className="px-3 py-2">Y</th><th className="px-3 py-2">Z</th><th className="px-3 py-2">샘플 나이</th></tr></thead><tbody>{[{ label: '가속도 · m/s²', value: imu.accel, age: imu.accelGyroAgeMs }, { label: '각속도 · °/s', value: imu.gyro, age: imu.accelGyroAgeMs }, { label: '지자기 · µT', value: imu.mag, age: imu.magAgeMs }].map(row => <tr key={row.label} className="border-b border-slate-100"><th className="px-3 py-3 text-left font-medium">{row.label}</th><td className="px-3 py-3 font-mono">{fmt(row.value?.x)}</td><td className="px-3 py-3 font-mono">{fmt(row.value?.y)}</td><td className="px-3 py-3 font-mono">{fmt(row.value?.z)}</td><td className="px-3 py-3 text-slate-500">{row.age == null || !Number.isFinite(row.age) ? '—' : `${Math.floor(row.age)}ms`}</td></tr>)}</tbody></table></div>
        <p className="text-xs text-slate-500 mt-3">유실되거나 오래된 IMU 샘플은 —로 표시합니다.</p>
      </section>
      {boat.connection?.mode === 'mock' && <section className={`${card} flex flex-wrap items-center justify-between gap-3`}><div><h2 className="font-bold text-sm flex items-center gap-2"><ShieldCheck className="w-4 h-4 text-teal-700" />모의 장치 통신 유실 시험</h2><p className="text-xs text-slate-500 mt-1">복구해도 자동으로 세션을 다시 시작하지 않습니다.</p></div><div className="flex gap-2"><button type="button" className={button} onClick={() => void setMockConnection(false)}>모의 통신 끊기</button><button type="button" className={button} onClick={() => void setMockConnection(true)}>모의 통신 복구</button></div>{mockError && <p role="alert" className="text-rose-700 text-sm">{mockError}</p>}</section>}
    </div>
  );
}
