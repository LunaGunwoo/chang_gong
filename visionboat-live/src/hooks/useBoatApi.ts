import { useCallback, useEffect, useRef, useState } from 'react';
import { ApiRequestError, BoatApiClient, toControlCommand, type ApiConnection, type BoatControlResult, type BoatStatus } from '../api/boatApi';
import type { BoatActuators } from '../types/telemetry';

const api = new BoatApiClient({ timeoutMs: 1200 });
const neutral: BoatActuators = { throttle: 0, rudderDeg: 0 };
const message = (error: unknown) => error instanceof Error ? error.message : 'API 요청에 실패했어.';

function isTransientError(err: unknown): boolean {
  if (err instanceof ApiRequestError) {
    return err.code === 'unavailable' || err.status === 502 || err.status === 504;
  }
  if (err instanceof DOMException && err.name === 'TimeoutError') return true;
  return err instanceof TypeError;
}

function isRecoverableDrop(err: unknown): boolean {
  if (isTransientError(err)) return true;
  if (err instanceof ApiRequestError && err.code === 'invalid_session') return true;
  if (err instanceof Error) {
    return err.message.includes('watchdog_timeout') || err.message.includes('wifi_lost');
  }
  return false;
}

export function useBoatApi({ autoConnect = false, autoRecover = false }: { autoConnect?: boolean; autoRecover?: boolean } = {}) {
  const [connection, setConnection] = useState<ApiConnection | null>(null);
  const [status, setStatus] = useState<BoatStatus | null>(null);
  const [receivedAt, setReceivedAt] = useState(0);
  const [connected, setConnected] = useState(false);
  const [armed, setArmed] = useState(false);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const [ack, setAck] = useState<BoatControlResult | null>(null);
  const [applied, setApplied] = useState<BoatActuators>(neutral);
  const [reversing, setReversing] = useState(false);
  const [stopConfirmed, setStopConfirmed] = useState<boolean | null>(null);
  const [recovering, setRecovering] = useState(false);
  const [reconnectAttempts, setReconnectAttempts] = useState(0);
  const mounted = useRef(false);
  const autoConnectAttempted = useRef(false);
  const autoRecoverRef = useRef(autoRecover);
  const connectedRef = useRef(false);
  const recoveringRef = useRef(false);
  const recoveryTimer = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
  const armRef = useRef<(() => Promise<void>) | null>(null);
  const session = useRef<string | null>(null);
  const generation = useRef(0);
  const setpoint = useRef<BoatActuators>(neutral);
  const statusRef = useRef<BoatStatus | null>(null);
  const timer = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
  const operation = useRef(false);
  const arming = useRef(false);
  const pendingArm = useRef(false);
  const pendingDirection = useRef<BoatActuators | null>(null);
  const neutralAckAt = useRef<number | null>(null);
  const lastDirection = useRef(0);

  useEffect(() => {
    autoRecoverRef.current = autoRecover;
  }, [autoRecover]);

  const setConnectedSafe = useCallback((next: boolean) => {
    connectedRef.current = next;
    if (mounted.current) setConnected(next);
  }, []);

  const clearRecovery = useCallback(() => {
    clearTimeout(recoveryTimer.current);
    recoveryTimer.current = undefined;
    recoveringRef.current = false;
    if (mounted.current) {
      setRecovering(false);
      setReconnectAttempts(0);
    }
  }, []);

  const saveStatus = useCallback((next: BoatStatus) => {
    statusRef.current = next;
    if (mounted.current) { setStatus(next); setReceivedAt(Date.now()); }
  }, []);

  const stop = useCallback(async () => {
    clearRecovery();
    const epoch = ++generation.current;
    session.current = null;
    arming.current = false; pendingDirection.current = null; neutralAckAt.current = null;
    if (mounted.current) setReversing(false);
    clearTimeout(timer.current);
    setpoint.current = neutral;
    if (mounted.current) { setArmed(false); setApplied(neutral); setBusy(true); setStopConfirmed(null); }
    operation.current = true;
    try {
      await api.stop();
      const next = await api.status();
      if (epoch !== generation.current) return;
      saveStatus(next);
      const confirmed = next.state !== 'armed' && next.output?.steering === 0 && next.output?.throttle_pct === 0;
      if (!confirmed) throw new Error('정지 요청 후 중립 출력을 확인하지 못했어.');
      if (mounted.current) { setStopConfirmed(true); setError(''); }
    } catch (err) {
      if (mounted.current && epoch === generation.current) { setStopConfirmed(false); setError(`정지 확인 실패: ${message(err)}`); }
    } finally {
      if (epoch === generation.current) { operation.current = false; if (mounted.current) setBusy(false); }
    }
  }, [clearRecovery, saveStatus]);

  const fail = useCallback(async (err: unknown, epoch: number) => {
    if (epoch !== generation.current) return;
    const reason = message(err);
    const shouldRecover = autoRecoverRef.current && isRecoverableDrop(err);
    await stop();
    if (!mounted.current || generation.current !== epoch + 1) return;
    if (!shouldRecover) {
      setError(reason + ' 제어 전송을 중단하고 정지를 요청했어.');
      return;
    }
    const recEpoch = generation.current;
    recoveringRef.current = true;
    setRecovering(true);
    setReconnectAttempts(1);
    setError(`${reason} — 통신 자동 복구 중...`);

    const attemptRecover = async (attempt: number) => {
      if (!mounted.current || recEpoch !== generation.current || !autoRecoverRef.current || !recoveringRef.current) return;
      setReconnectAttempts(attempt);
      try {
        const next = await api.status();
        if (!mounted.current || recEpoch !== generation.current || !recoveringRef.current) return;
        saveStatus(next);
        setConnectedSafe(true);
        if (next.state === 'fault') {
          clearRecovery();
          setError('장치 오류(fault)로 자동 복구를 중단했어.');
          return;
        }
        if (next.state === 'stopped' && next.output?.steering === 0 && next.output?.throttle_pct === 0) {
          clearRecovery();
          await armRef.current?.();
          return;
        }
      } catch {
        // Keep waiting quietly until ESP32 becomes reachable again or operator stops.
      }
      if (!mounted.current || recEpoch !== generation.current || !autoRecoverRef.current || !recoveringRef.current) return;
      recoveryTimer.current = setTimeout(() => void attemptRecover(attempt + 1), 450);
    };

    recoveryTimer.current = setTimeout(() => void attemptRecover(1), 450);
  }, [clearRecovery, saveStatus, setConnectedSafe, stop]);

  const connect = useCallback(async () => {
    if (operation.current || pendingArm.current || session.current) return;
    clearRecovery();
    const epoch = ++generation.current;
    operation.current = true; setBusy(true); setError('');
    try {
      const meta = await api.connection();
      if (!mounted.current || epoch !== generation.current) return;
      if (!meta.configured) throw new Error('서버의 ESP32 주소와 키를 먼저 설정해줘.');
      const next = await api.status();
      if (!mounted.current || epoch !== generation.current) return;
      setConnection(meta); saveStatus(next); setConnectedSafe(true); setStopConfirmed(null);
    } catch (err) { if (mounted.current && epoch === generation.current) { setError(message(err)); setConnectedSafe(false); } }
    finally { if (epoch === generation.current) { operation.current = false; if (mounted.current) setBusy(false); } }
  }, [clearRecovery, saveStatus, setConnectedSafe]);

  const arm = useCallback(async () => {
    if (operation.current || pendingArm.current || session.current || !connectedRef.current) return;
    const epoch = ++generation.current;
    operation.current = true; arming.current = true; pendingArm.current = true; setBusy(true); setError(''); setAck(null); setStopConfirmed(null);
    pendingDirection.current = null; neutralAckAt.current = null; lastDirection.current = 0; setReversing(false);
    setpoint.current = neutral; setApplied(neutral);
    try {
      const before = await api.status();
      if (!mounted.current || epoch !== generation.current) return;
      if (before.state !== 'stopped' || before.output?.steering !== 0 || before.output?.throttle_pct !== 0) throw new Error('장치가 정지·중립 상태여야 시작할 수 있어.');
      saveStatus(before);
      const result = await api.arm();
      if (!mounted.current || epoch !== generation.current) { await api.stop(); return; }
      if (result.watchdog_ms < 400 || result.watchdog_ms !== before.limits.watchdog_ms) throw new Error('watchdog 설정이 현재 10Hz 제어 조건과 맞지 않아.');
      session.current = result.session_id;
      setArmed(true);
      let sequence = 0;
      let transientFailures = 0;
      let lastUiSyncAt = 0;
      let lastUiOutput: { steering: number; throttle_pct: number } | null = null;
      const tick = async () => {
        const currentSession = session.current;
        if (!currentSession || epoch !== generation.current || !mounted.current) return;
        const sent = performance.now();
        try {
          const limits = statusRef.current!.limits;
          const command = toControlCommand(setpoint.current, limits, currentSession, ++sequence, statusRef.current!.api_version);
          const reply = await api.control(command);
          if (epoch !== generation.current || !mounted.current) return;
          transientFailures = 0;
          const nextStatus = statusRef.current
            ? {
                ...statusRef.current,
                state: 'armed' as const,
                stop_reason: null,
                last_seq: reply.seq,
                output: reply.output,
              }
            : null;
          if (nextStatus) statusRef.current = nextStatus;
          const nowMs = performance.now();
          const outputChanged =
            !lastUiOutput ||
            lastUiOutput.throttle_pct !== reply.output.throttle_pct ||
            lastUiOutput.steering !== reply.output.steering;
          if (lastUiSyncAt === 0 || outputChanged || nowMs - lastUiSyncAt >= 180) {
            lastUiSyncAt = nowMs;
            lastUiOutput = reply.output;
            setAck(reply);
            if (nextStatus && mounted.current) {
              setStatus(nextStatus);
              setReceivedAt(Date.now());
            }
          }
          if (reply.output.throttle_pct !== 0) lastDirection.current = Math.sign(reply.output.throttle_pct);
          if (pendingDirection.current && reply.output.throttle_pct === 0) {
            neutralAckAt.current ??= performance.now();
            const wait = statusRef.current?.limits.direction_change_delay_ms ?? 300;
            if (performance.now() - neutralAckAt.current >= wait) {
              const next = pendingDirection.current;
              pendingDirection.current = null; neutralAckAt.current = null;
              setpoint.current = next; setApplied(next); setReversing(false);
            }
          }
          timer.current = setTimeout(tick, Math.max(0, 50 - (performance.now() - sent)));
        } catch (err) {
          if (epoch !== generation.current || !mounted.current) return;
          if (isTransientError(err) && transientFailures < 2) {
            transientFailures += 1;
            timer.current = setTimeout(tick, 10);
            return;
          }
          await fail(err, epoch);
        }
      };
      void tick();
    } catch (err) { await fail(err, epoch); }
    finally { pendingArm.current = false; if (epoch === generation.current) { operation.current = false; arming.current = false; if (mounted.current) setBusy(false); } }
  }, [saveStatus, fail]);

  useEffect(() => {
    armRef.current = arm;
  }, [arm]);

  const apply = useCallback((command: BoatActuators) => {
    if (!session.current || !statusRef.current) return;
    try {
      toControlCommand(command, statusRef.current.limits, session.current, 1, statusRef.current.api_version);
      const direction = Math.sign(command.throttle);
      if (direction && lastDirection.current !== 0 && direction !== lastDirection.current) {
        if (pendingDirection.current && Math.sign(pendingDirection.current.throttle) === direction) {
          pendingDirection.current = { ...command };
        } else {
          pendingDirection.current = { ...command };
          neutralAckAt.current = null;
        }
        setpoint.current = neutral; setApplied(neutral); setReversing(true);
      } else {
        pendingDirection.current = null; neutralAckAt.current = null;
        setpoint.current = { ...command }; setApplied({ ...command }); setReversing(false);
      }
      setError('');
    } catch (err) { setError(message(err)); }
  }, []);

  useEffect(() => {
    mounted.current = true;
    void api.connection().then(meta => { if (mounted.current) setConnection(meta); }).catch(err => { if (mounted.current) setError(message(err)); });
    const interrupt = () => { if (session.current || arming.current) void stop(); };
    const visibility = () => { if (document.hidden) interrupt(); };
    window.addEventListener('blur', interrupt);
    document.addEventListener('visibilitychange', visibility);
    window.addEventListener('pagehide', interrupt);
    return () => {
      mounted.current = false;
      const hadSession = session.current !== null;
      ++generation.current; session.current = null; clearTimeout(timer.current);
      clearTimeout(recoveryTimer.current);
      recoveringRef.current = false;
      if (hadSession) void api.stop().catch(() => undefined);
      window.removeEventListener('blur', interrupt);
      document.removeEventListener('visibilitychange', visibility);
      window.removeEventListener('pagehide', interrupt);
    };
  }, [stop]);

  useEffect(() => {
    if (!autoConnect || autoConnectAttempted.current || connected || busy ||
        connection?.mode !== 'esp32' || !connection.configured) return;
    autoConnectAttempted.current = true;
    void connect();
  }, [autoConnect, busy, connect, connected, connection]);

  useEffect(() => {
    if (connected || !autoRecover || !connection?.configured || recovering) return;
    let cancelled = false;
    let retryTimer: ReturnType<typeof setTimeout>;
    const retry = async () => {
      if (cancelled || recoveringRef.current || operation.current || pendingArm.current || session.current) return;
      try {
        const next = await api.status();
        if (cancelled || !mounted.current) return;
        saveStatus(next);
        setConnectedSafe(true);
        setError('');
        setStopConfirmed(null);
        return;
      } catch {
        // Retry silently until ESP32 becomes reachable again.
      }
      if (!cancelled) retryTimer = setTimeout(() => void retry(), 1200);
    };
    retryTimer = setTimeout(() => void retry(), 1200);
    return () => { cancelled = true; clearTimeout(retryTimer); };
  }, [connected, autoRecover, connection?.configured, recovering, saveStatus, setConnectedSafe]);

  useEffect(() => {
    if (!connected) return;
    let cancelled = false;
    let pollTimer: ReturnType<typeof setTimeout>;
    let pollTransientFailures = 0;
    const poll = async () => {
      const requestSession = session.current;
      const epoch = generation.current;
      try {
        const next = await api.status();
        if (cancelled || epoch !== generation.current || requestSession !== session.current) return;
        pollTransientFailures = 0;
        saveStatus(next);
        if (requestSession && next.state !== 'armed') await fail(new Error(`장치가 제어를 종료했어: ${next.stop_reason || next.state}`), epoch);
      } catch (err) {
        if (!cancelled && epoch === generation.current) {
          if (requestSession) {
            if (!isTransientError(err)) await fail(err, epoch);
          } else if (isTransientError(err) && pollTransientFailures < 2) {
            pollTransientFailures += 1;
          } else {
            setError(message(err));
            setConnectedSafe(false);
          }
        }
      } finally { if (!cancelled) pollTimer = setTimeout(poll, session.current ? 2000 : 250); }
    };
    void poll();
    return () => { cancelled = true; clearTimeout(pollTimer); };
  }, [connected, saveStatus, setConnectedSafe, fail]);

  return { connection, status, receivedAt, connected, armed, busy, error, ack, applied, stopConfirmed, reversing, recovering, reconnectAttempts, connect, arm, apply, stop, api };
}
