import { useCallback, useEffect, useRef, useState } from 'react';
import { BoatApiClient, type PanTiltConnection, type PanTiltStatus } from '../api/boatApi';

const client = new BoatApiClient({ timeoutMs: 8000 });
const text = (err: unknown) => err instanceof Error ? err.message : '팬틸트 요청 실패';
export function usePanTiltApi() {
  const [status, setStatus] = useState<PanTiltStatus | null>(null);
  const [busy, setBusy] = useState(false);
  const [sending, setSending] = useState(false);
  const [error, setError] = useState('');
  const session = useRef<PanTiltConnection | null>(null);
  const mounted = useRef(false);
  const epoch = useRef(0);
  const pending = useRef(false);
  const releasing = useRef(false);
  const sendingRef = useRef(false);
  const timer = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
  const command = useRef<{ pan: number; tilt: number } | null>(null);

  const release = useCallback(async () => {
    if (releasing.current) return;
    releasing.current = true;
    const generation = ++epoch.current; clearTimeout(timer.current); command.current = null; sendingRef.current = false;
    const previous = session.current; session.current = null;
    if (mounted.current) { setSending(false); setBusy(true); }
    pending.current = true;
    try {
      const result = await client.releasePanTilt(previous?.session);
      if (mounted.current) { setStatus(result); setError(''); }
    } catch (err) { if (mounted.current) setError(`PWM 해제 확인 실패: ${text(err)}`); }
    finally { if (generation === epoch.current) { pending.current = false; releasing.current = false; if (mounted.current) setBusy(false); } }
  }, []);

  const connect = useCallback(async () => {
    if (pending.current || session.current) return;
    const generation = ++epoch.current;
    pending.current = true; setBusy(true); setError('');
    try {
      const result = await client.connectPanTilt();
      if (!mounted.current || generation !== epoch.current) { await client.releasePanTilt(result.session); return; }
      session.current = result; setStatus(result);
    } catch (err) { if (mounted.current && generation === epoch.current) setError(text(err)); }
    finally { if (generation === epoch.current) { pending.current = false; if (mounted.current) setBusy(false); } }
  }, []);

  const apply = useCallback((pan: number, tilt: number) => {
    const current = session.current;
    if (!current || pending.current) return;
    const limits = current.limits;
    if (!Number.isFinite(pan) || !Number.isFinite(tilt) || pan < limits.pan_min_deg || pan > limits.pan_max_deg || tilt < limits.tilt_min_deg || tilt > limits.tilt_max_deg) { setError('장치가 보고한 각도 범위를 확인해줘.'); return; }
    command.current = { pan, tilt };
    if (sendingRef.current) return;
    sendingRef.current = true;
    const generation = ++epoch.current;
    setSending(true); setError('');
    const tick = async () => {
      const position = command.current;
      if (!mounted.current || !position || generation !== epoch.current || session.current !== current) return;
      try {
        const result = await client.setPanTilt(current.session, position.pan, position.tilt);
        if (!mounted.current || generation !== epoch.current) return;
        setStatus(result);
        timer.current = setTimeout(tick, 650);
      } catch (err) {
        if (generation !== epoch.current) return;
        const reason = text(err);
        await release();
        if (mounted.current) setError(reason);
      }
    };
    void tick();
  }, [release]);

  useEffect(() => {
    mounted.current = true;
    void client.panTiltStatus().then(result => { if (mounted.current) setStatus(result); }).catch(err => { if (mounted.current) setError(text(err)); });
    const interrupt = () => { if (session.current || pending.current) void release(); };
    const hidden = () => { if (document.hidden) interrupt(); };
    window.addEventListener('blur', interrupt);
    document.addEventListener('visibilitychange', hidden);
    window.addEventListener('pagehide', interrupt);
    return () => {
      mounted.current = false; ++epoch.current; clearTimeout(timer.current);
      const previous = session.current; session.current = null; command.current = null;
      if (previous) void client.releasePanTilt(previous.session).catch(() => undefined);
      window.removeEventListener('blur', interrupt);
      document.removeEventListener('visibilitychange', hidden);
      window.removeEventListener('pagehide', interrupt);
    };
  }, [release]);
  return { status, connected: status?.connected === true && session.current !== null, busy, sending, error, connect, apply, release };
}
