import assert from 'node:assert/strict';
import test from 'node:test';
import { act, create, type ReactTestRenderer } from 'react-test-renderer';
import type { ApiConnection, BoatStatus, FetchLike } from '../api/boatApi';

// One dispatcher is installed before importing the hook's module-level client.
// Every test is serial and gets its own transport; no actual HTTP is performed.
const mockWindow = new EventTarget();
const mockDocument = Object.assign(new EventTarget(), { hidden: false });
Object.assign(globalThis, {
  window: mockWindow,
  document: mockDocument,
  IS_REACT_ACT_ENVIRONMENT: true,
});

interface Call { path: string; method: string; body: unknown }
interface Deferred<T> { promise: Promise<T>; resolve: (value: T) => void }
function deferred<T>(): Deferred<T> {
  let resolve!: (value: T) => void;
  const promise = new Promise<T>(done => { resolve = done; });
  return { promise, resolve };
}
const json = (value: unknown) => new Response(JSON.stringify(value), {
  status: 200, headers: { 'Content-Type': 'application/json' },
});
const empty = () => new Response(null, { status: 204 });
const metadata: ApiConnection = {
  mode: 'mock', configured: true, pantilt_mode: 'mock', pantilt_configured: true,
};
const stoppedStatus = (): BoatStatus => ({
  api_version: '0.2.0', state: 'stopped', stop_reason: 'requested',
  uptime_ms: 1, last_seq: null, output: { steering: 0, throttle_pct: 0 },
  limits: { min_throttle_pct: 70, max_throttle_pct: 100, watchdog_ms: 500 },
  imu: null,
});

class Transport {
  calls: Call[] = [];
  status = stoppedStatus();
  metadata = metadata;
  private waits = new Map<string, Deferred<Response>[]>();
  private armCount = 0;

  delay(method: string, path: string) {
    const gate = deferred<Response>();
    const key = `${method} ${path}`;
    this.waits.set(key, [...(this.waits.get(key) ?? []), gate]);
    return gate;
  }
  count(method: string, path: string) {
    return this.calls.filter(call => call.method === method && call.path === path).length;
  }
  fetch: FetchLike = async (input, init) => {
    const path = String(input);
    const method = init?.method ?? 'GET';
    const body = typeof init?.body === 'string' ? JSON.parse(init.body) : null;
    this.calls.push({ path, method, body });
    const key = `${method} ${path}`;
    const waiting = this.waits.get(key)?.shift();
    if (waiting) return waiting.promise;
    if (key === 'GET /api/connection') return json(this.metadata);
    if (key === 'GET /api/boat/status') return json(this.status);
    if (key === 'POST /api/boat/arm') {
      this.armCount += 1;
      this.status = { ...this.status, state: 'armed', stop_reason: null };
      return json({ session_id: this.armCount.toString(16).padStart(32, '0'), watchdog_ms: 500 });
    }
    if (key === 'POST /api/boat/control') {
      this.status = { ...this.status, state: 'armed', stop_reason: null,
        last_seq: body.seq, output: { steering: body.steering, throttle_pct: body.throttle_pct } };
      return json({ seq: body.seq, output: this.status.output });
    }
    if (key === 'POST /api/boat/stop') {
      this.status = stoppedStatus();
      return empty();
    }
    throw new Error(`Unexpected mocked route: ${key}`);
  };
}

let activeTransport: Transport | undefined;
globalThis.fetch = ((input: unknown, init?: RequestInit) => {
  if (!activeTransport) throw new Error('No active mock transport');
  return activeTransport.fetch(String(input), init);
}) as typeof fetch;
const { useBoatApi } = await import('./useBoatApi');
type HookValue = ReturnType<typeof useBoatApi>;
const flush = async () => { for (let i = 0; i < 8; i++) await Promise.resolve(); };
const after = (ms: number) => new Promise<void>(resolve => setTimeout(resolve, ms));

async function mount({
  autoConnect = false,
  autoRecover = false,
  mode = 'mock',
}: { autoConnect?: boolean; autoRecover?: boolean; mode?: ApiConnection['mode'] } = {}) {
  const transport = new Transport();
  transport.metadata = { ...metadata, mode };
  activeTransport = transport;
  mockDocument.hidden = false;
  let latest!: HookValue;
  function Probe() { latest = useBoatApi({ autoConnect, autoRecover }); return null; }
  let renderer!: ReactTestRenderer;
  let unmounted = false;
  await act(async () => { renderer = create(<Probe />); await flush(); });
  return {
    transport,
    get value() { return latest; },
    async connect() {
      await act(async () => { await latest.connect(); await flush(); });
      assert.equal(latest.connected, true);
    },
    async unmount() {
      if (unmounted) return;
      unmounted = true;
      await act(async () => { renderer.unmount(); await flush(); });
    },
  };
}

test('live dashboard auto-connect only queries status and never arms on mount or exit', { concurrency: false }, async () => {
  const harness = await mount({ autoConnect: true, mode: 'esp32' });
  try {
    await act(async () => { await flush(); });
    assert.equal(harness.value.connected, true);
    assert.equal(harness.value.armed, false);
    assert.ok(harness.transport.count('GET', '/api/boat/status') > 0);
  } finally { await harness.unmount(); }
  assert.ok(harness.transport.calls.every(call => call.method === 'GET'));
});

for (const interruption of ['stop', 'unmount'] as const) {
  test(`pre-arm status delayed: ${interruption} prevents sending arm`, { concurrency: false }, async () => {
    const harness = await mount();
    try {
      await harness.connect();
      const beforeArm = harness.transport.delay('GET', '/api/boat/status');
      let arming!: Promise<void>;
      await act(async () => { arming = harness.value.arm(); await flush(); });
      assert.equal(harness.transport.count('POST', '/api/boat/arm'), 0);
      if (interruption === 'stop') {
        await act(async () => { await harness.value.stop(); });
      } else {
        await harness.unmount();
      }
      await act(async () => { beforeArm.resolve(json(stoppedStatus())); await arming; });
      assert.equal(harness.transport.count('POST', '/api/boat/arm'), 0);
      assert.equal(harness.transport.count('POST', '/api/boat/control'), 0);
      if (interruption === 'stop') {
        assert.equal(harness.value.armed, false);
        assert.equal(harness.value.stopConfirmed, true);
        assert.equal(harness.value.busy, false);
      }
    } finally { await harness.unmount(); }
  });
}

test('blur during pending arm cancels the late session without a heartbeat', { concurrency: false }, async () => {
  const harness = await mount();
  try {
    await harness.connect();
    const lateArm = harness.transport.delay('POST', '/api/boat/arm');
    let arming!: Promise<void>;
    await act(async () => { arming = harness.value.arm(); await flush(); });
    assert.equal(harness.transport.count('POST', '/api/boat/arm'), 1);
    await act(async () => { mockWindow.dispatchEvent(new Event('blur')); await flush(); });
    assert.equal(harness.transport.count('POST', '/api/boat/stop'), 1);
    await act(async () => {
      lateArm.resolve(json({ session_id: 'a'.repeat(32), watchdog_ms: 500 }));
      await arming;
      await after(120);
    });
    assert.equal(harness.transport.count('POST', '/api/boat/stop'), 2,
      'late successful arm must be followed by cleanup stop');
    assert.equal(harness.transport.count('POST', '/api/boat/control'), 0);
    assert.equal(harness.value.armed, false);
    assert.equal(harness.value.stopConfirmed, true);
    assert.equal(harness.value.busy, false);
  } finally { await harness.unmount(); }
});

test('a stale connect cannot unlock an in-flight stop', { concurrency: false }, async () => {
  const harness = await mount();
  try {
    const lateConnection = harness.transport.delay('GET', '/api/connection');
    let connecting!: Promise<void>;
    await act(async () => { connecting = harness.value.connect(); await flush(); });
    const delayedStop = harness.transport.delay('POST', '/api/boat/stop');
    let stopping!: Promise<void>;
    await act(async () => { stopping = harness.value.stop(); await flush(); });
    assert.equal(harness.value.busy, true);
    await act(async () => { lateConnection.resolve(json(metadata)); await connecting; });
    assert.equal(harness.value.connected, false);
    assert.equal(harness.value.busy, true, 'stale connect finally must preserve stop lock');
    const requestsBefore = harness.transport.calls.length;
    await act(async () => { await harness.value.connect(); await harness.value.arm(); await flush(); });
    assert.equal(harness.transport.calls.length, requestsBefore, 'pending stop rejects new operations');
    await act(async () => { delayedStop.resolve(empty()); await stopping; });
    assert.equal(harness.value.busy, false);
    assert.equal(harness.value.stopConfirmed, true);
  } finally { await harness.unmount(); }
});

test('a late arm keeps new arming blocked until its cleanup stop completes', { concurrency: false }, async () => {
  const harness = await mount();
  try {
    await harness.connect();
    const lateArm = harness.transport.delay('POST', '/api/boat/arm');
    let arming!: Promise<void>;
    await act(async () => { arming = harness.value.arm(); await flush(); });
    await act(async () => { await harness.value.stop(); });
    const cleanup = harness.transport.delay('POST', '/api/boat/stop');
    await act(async () => {
      lateArm.resolve(json({ session_id: 'b'.repeat(32), watchdog_ms: 500 }));
      await flush();
    });
    assert.equal(harness.transport.count('POST', '/api/boat/stop'), 2);
    const requestsBefore = harness.transport.calls.length;
    await act(async () => { await harness.value.arm(); await harness.value.connect(); await flush(); });
    assert.equal(harness.transport.calls.length, requestsBefore,
      'new arm or connect must not pass while stale session cleanup is pending');
    assert.equal(harness.transport.count('POST', '/api/boat/control'), 0);
    await act(async () => { cleanup.resolve(empty()); await arming; });
    await act(async () => { await harness.value.arm(); await flush(); });
    assert.equal(harness.transport.count('POST', '/api/boat/arm'), 2,
      'arming becomes available again after cleanup');
    assert.equal(harness.value.armed, true);
    assert.ok(harness.transport.count('POST', '/api/boat/control') >= 1);
    await act(async () => { await harness.value.stop(); });
  } finally { await harness.unmount(); }
});

test('transient 502 unavailable errors retry without disarming; 3rd failure or 409/503 stops', { concurrency: false }, async () => {
  const errJson = (status: number, code: string) =>
    new Response(JSON.stringify({ code, message: code }), {
      status,
      headers: { 'Content-Type': 'application/json' },
    });

  const harness = await mount();
  try {
    await harness.connect();
    await act(async () => { await harness.value.arm(); await flush(); });
    assert.equal(harness.value.armed, true);

    // 1) Inject 1 transient 502 on status poll + 2 transient 502s on control -> must stay armed
    const sFail = harness.transport.delay('GET', '/api/boat/status');
    await act(async () => {
      sFail.resolve(errJson(502, 'unavailable'));
      await flush();
    });
    assert.equal(harness.value.armed, true);
    assert.equal(harness.transport.count('POST', '/api/boat/stop'), 0);

    const cFail1 = harness.transport.delay('POST', '/api/boat/control');
    await act(async () => { await after(60); cFail1.resolve(errJson(502, 'unavailable')); await flush(); });
    assert.equal(harness.value.armed, true);
    const cFail2 = harness.transport.delay('POST', '/api/boat/control');
    await act(async () => { await after(20); cFail2.resolve(errJson(502, 'unavailable')); await flush(); });
    assert.equal(harness.value.armed, true);
    assert.equal(harness.transport.count('POST', '/api/boat/stop'), 0);

    // 2) Next control succeeds -> resets transient failure counter
    await act(async () => { await after(25); });
    assert.equal(harness.value.armed, true);

    // 3) 3 consecutive 502s -> stops cleanly
    for (let i = 0; i < 3; i++) {
      const gate = harness.transport.delay('POST', '/api/boat/control');
      await act(async () => { await after(i === 0 ? 60 : 20); gate.resolve(errJson(502, 'unavailable')); await flush(); });
    }
    assert.equal(harness.value.armed, false);
    assert.equal(harness.transport.count('POST', '/api/boat/stop'), 1);

    // 4) Non-transient 409 invalid_session stops on first error
    await act(async () => { await harness.value.arm(); await flush(); });
    assert.equal(harness.value.armed, true);
    const sessionErr = harness.transport.delay('POST', '/api/boat/control');
    await act(async () => { await after(60); sessionErr.resolve(errJson(409, 'invalid_session')); await flush(); });
    assert.equal(harness.value.armed, false);
    assert.equal(harness.transport.count('POST', '/api/boat/stop'), 2);
  } finally { await harness.unmount(); }
});

test('autoRecover re-arms at neutral after invalid_session drop and aborts on fault or manual stop', { concurrency: false }, async () => {
  const errJson = (status: number, code: string) =>
    new Response(JSON.stringify({ code, message: code }), {
      status,
      headers: { 'Content-Type': 'application/json' },
    });

  // 1) invalid_session triggers recovery and automatically re-arms at neutral
  const h1 = await mount({ autoRecover: true });
  try {
    await h1.connect();
    await act(async () => { await h1.value.arm(); await flush(); });
    h1.value.apply({ throttle: 0.75, rudderDeg: 15 });
    const drop = h1.transport.delay('POST', '/api/boat/control');
    await act(async () => { await after(60); drop.resolve(errJson(409, 'invalid_session')); await flush(); });
    assert.equal(h1.value.recovering, true);
    assert.equal(h1.value.armed, false);

    // Wait >450ms for recovery poll + automatic arm at neutral
    await act(async () => { await after(520); await flush(); });
    assert.equal(h1.value.recovering, false);
    assert.equal(h1.value.armed, true);
    assert.equal(h1.transport.count('POST', '/api/boat/arm'), 2);
    assert.deepEqual(h1.value.applied, { throttle: 0, rudderDeg: 0 });
    await act(async () => { await h1.value.stop(); });
  } finally { await h1.unmount(); }

  // 2) 503 fault does NOT auto-recover
  const h2 = await mount({ autoRecover: true });
  try {
    await h2.connect();
    await act(async () => { await h2.value.arm(); await flush(); });
    const fault = h2.transport.delay('POST', '/api/boat/control');
    await act(async () => { await after(60); fault.resolve(errJson(503, 'fault')); await flush(); });
    assert.equal(h2.value.recovering, false);
    assert.equal(h2.value.armed, false);
  } finally { await h2.unmount(); }

  // 3) Manual stop() cancels active recovery
  const h3 = await mount({ autoRecover: true });
  try {
    await h3.connect();
    await act(async () => { await h3.value.arm(); await flush(); });
    const drop = h3.transport.delay('POST', '/api/boat/control');
    await act(async () => { await after(60); drop.resolve(errJson(409, 'invalid_session')); await flush(); });
    assert.equal(h3.value.recovering, true);
    await act(async () => { await h3.value.stop(); await flush(); });
    assert.equal(h3.value.recovering, false);
    await act(async () => { await after(500); await flush(); });
    assert.equal(h3.value.armed, false);
    assert.equal(h3.transport.count('POST', '/api/boat/arm'), 1);
  } finally { await h3.unmount(); }
});
