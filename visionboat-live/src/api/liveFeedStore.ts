import { useEffect, useState } from 'react';
import { parseTelemetry, type LiveTelemetry } from './telemetryApi';

export interface CameraStatusState<T = Record<string, unknown>> {
  data: T | null;
  offline: boolean;
  updatedAt: number;
}

export interface TelemetryState {
  data: LiveTelemetry | null;
  updatedAt: number;
}

function createSharedPoller<S>(
  initialState: S,
  intervalMs: number,
  pollFn: (signal: AbortSignal, prev: S) => Promise<S>,
) {
  let state = initialState;
  const listeners = new Set<(next: S) => void>();
  let activeCount = 0;
  let timer: ReturnType<typeof setTimeout> | undefined;
  let lifecycle: AbortController | null = null;
  let running = false;

  const notify = () => {
    for (const listener of listeners) {
      listener(state);
    }
  };

  const scheduleNext = () => {
    if (activeCount <= 0 || !lifecycle || lifecycle.signal.aborted) return;
    timer = setTimeout(() => {
      void tick();
    }, intervalMs);
  };

  const tick = async () => {
    if (running || activeCount <= 0 || !lifecycle || lifecycle.signal.aborted) return;
    running = true;
    try {
      const next = await pollFn(lifecycle.signal, state);
      if (!lifecycle.signal.aborted) {
        state = next;
        notify();
      }
    } catch {
      // Keep running quietly until subscribers unmount or target recovers.
    } finally {
      running = false;
      scheduleNext();
    }
  };

  const retain = () => {
    activeCount += 1;
    if (activeCount === 1) {
      lifecycle = new AbortController();
      void tick();
    }
    return () => {
      activeCount = Math.max(0, activeCount - 1);
      if (activeCount === 0) {
        clearTimeout(timer);
        timer = undefined;
        lifecycle?.abort();
        lifecycle = null;
      }
    };
  };

  const setLocal = (updater: (prev: S) => S) => {
    state = updater(state);
    notify();
  };

  return {
    getSnapshot: () => state,
    subscribe(listener: (next: S) => void) {
      listeners.add(listener);
      return () => {
        listeners.delete(listener);
      };
    },
    retain,
    setLocal,
  };
}

const cameraPoller = createSharedPoller<CameraStatusState>(
  { data: null, offline: false, updatedAt: 0 },
  350,
  async (signal, prev) => {
    try {
      const res = await fetch('/camera/status', {
        cache: 'no-store',
        signal: AbortSignal.any([signal, AbortSignal.timeout(1000)]),
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const json = (await res.json()) as Record<string, unknown>;
      return { data: json, offline: false, updatedAt: Date.now() };
    } catch {
      if (signal.aborted) return prev;
      return { ...prev, offline: true };
    }
  },
);

const telemetryPoller = createSharedPoller<TelemetryState>(
  { data: null, updatedAt: 0 },
  350,
  async (signal, prev) => {
    const res = await fetch('/api/telemetry', {
      cache: 'no-store',
      signal: AbortSignal.any([signal, AbortSignal.timeout(1000)]),
    });
    if (!res.ok) return prev;
    const parsed = parseTelemetry(await res.json());
    return { data: parsed, updatedAt: Date.now() };
  },
);

/**
 * Subscribe to the single shared `/camera/status` poller to prevent Chrome HTTP/1.1
 * 6-socket connection pool exhaustion across multiple panels.
 */
export function useSharedCameraStatus<T = Record<string, unknown>>(active = true): CameraStatusState<T> {
  const [snap, setSnap] = useState<CameraStatusState>(() => cameraPoller.getSnapshot());

  useEffect(() => {
    setSnap(cameraPoller.getSnapshot());
    const unsub = cameraPoller.subscribe(setSnap);
    if (!active) return unsub;
    const release = cameraPoller.retain();
    return () => {
      release();
      unsub();
    };
  }, [active]);

  return snap as CameraStatusState<T>;
}

/**
 * Synchronously update the cached `/camera/status` payload across all subscribers
 * after a local configuration mutation.
 */
export function patchSharedCameraStatus(
  updater: (prev: Record<string, unknown> | null) => Record<string, unknown> | null,
): void {
  cameraPoller.setLocal((prev) => ({
    ...prev,
    data: updater(prev.data),
    updatedAt: Date.now(),
  }));
}

/**
 * Subscribe to the single shared `/api/telemetry` poller.
 */
export function useSharedTelemetry(active = true): TelemetryState {
  const [snap, setSnap] = useState<TelemetryState>(() => telemetryPoller.getSnapshot());

  useEffect(() => {
    setSnap(telemetryPoller.getSnapshot());
    const unsub = telemetryPoller.subscribe(setSnap);
    if (!active) return unsub;
    const release = telemetryPoller.retain();
    return () => {
      release();
      unsub();
    };
  }, [active]);

  return snap;
}
