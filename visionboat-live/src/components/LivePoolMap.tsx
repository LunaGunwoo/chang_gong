import { useEffect, useMemo, useRef, useState } from 'react';
import { currentPoseSource, DISPLAY_MAX_AGE_MS, parseTelemetry, type CameraPose, type LiveTelemetry, type PoolPoint, type PoseSource, type TelemetryPoint } from '../api/telemetryApi';
import { useSharedCameraStatus } from '../api/liveFeedStore';
import { TANK_DIMENSIONS } from '../simulation/kinematics';

type AnchorMarker = { id: number; label: string; xy: [number, number]; visible: boolean; mapped: boolean };
type CameraMapOverlay = {
  world_map?: {
    map_frozen?: boolean;
    anchors?: Record<string, { id: number; label: string; visible: boolean; mapped: boolean; world_xy_m: [number, number] | null }>;
  } | null;
  calibration?: {
    map_frozen?: boolean;
    learned_anchor_xy?: Record<string, [number, number]>;
  } | null;
};

type Feed = { receivedAt: number; roundTripMs: number; data: LiveTelemetry };
type SeriesName = 'speed_mps' | 'yaw_rate_dps' | 'position_residual_m' | 'throttle_pct';
type MapSnapshot = { pose: CameraPose | null; raw: CameraPose | null; target: PoolPoint | null };

const emptyHistory: TelemetryPoint[] = [];
const radius = TANK_DIMENSIONS.radius;
const mapSize = 380;
const center = mapSize / 2;
const innerRadius = 150;
const blue = '#1e5fb0';
const teal = '#0f766e';
const copper = '#ba6b0c';
const muted = '#64748b';
const grid = '#d8e4e9';

const sourceLabels: Record<PoseSource, string> = {
  waiting: '카메라 위치 대기',
  camera: '카메라 관측',
  fused: '카메라·IMU 융합',
  predicted: '짧은 IMU 예측',
  imu_fallback: '가속·속도/IMU 예측 유지',
  stale: '위치 만료 또는 검출 유실',
};

const numberText = (value: number | null | undefined, digits: number, unit: string) =>
  value != null ? `${value.toFixed(digits)}${unit}` : '—';
const ageText = (value: number | null) => value === null ? '—' : `${Math.max(0, Math.floor(value))} ms`;
const coordinateText = (point: PoolPoint | null) => point === null ? '—' : `(${point.x_m.toFixed(3)}, ${point.y_m.toFixed(3)}) m`;
const mapPoint = (x: number, y: number): [number, number] =>
  [center + x / radius * innerRadius, center - y / radius * innerRadius];

function poolPath(ctx: CanvasRenderingContext2D) {
  ctx.beginPath();
  ctx.arc(center, center, innerRadius, 0, 2 * Math.PI);
}

function drawTrail(ctx: CanvasRenderingContext2D, points: TelemetryPoint[], raw: boolean) {
  ctx.beginPath();
  let previous: number | null = null;
  for (const item of points) {
    const x = raw ? item.raw_x_m : item.fused_x_m;
    const y = raw ? item.raw_y_m : item.fused_y_m;
    if (x === null || y === null) { previous = null; continue; }
    const location = mapPoint(x, y);
    if (previous === null || item.t_ms - previous > 1000) ctx.moveTo(...location);
    else ctx.lineTo(...location);
    previous = item.t_ms;
  }
  ctx.strokeStyle = raw ? teal : blue;
  ctx.lineWidth = raw ? 1.6 : 2.4;
  ctx.globalAlpha = raw ? 0.58 : 0.82;
  if (raw) ctx.setLineDash([4, 4]);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.globalAlpha = 1;
}

function drawMarker(ctx: CanvasRenderingContext2D, item: CameraPose | PoolPoint, color: string, outline: boolean) {
  if (Math.hypot(item.x_m, item.y_m) > radius + 0.01) return;
  const [x, y] = mapPoint(item.x_m, item.y_m);
  ctx.save();
  ctx.translate(x, y);
  ctx.fillStyle = color;
  ctx.strokeStyle = outline ? color : '#ffffff';
  ctx.lineWidth = 2;
  ctx.beginPath();
  if ('yaw_deg' in item) {
    ctx.rotate(-item.yaw_deg * Math.PI / 180);
    ctx.moveTo(13, 0);
    ctx.lineTo(-8, -8);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-8, 8);
    ctx.closePath();
  } else {
    ctx.arc(0, 0, 7, 0, 2 * Math.PI);
  }
  if (!outline) ctx.fill();
  ctx.stroke();
  ctx.restore();
}

function drawAnchorMarker(ctx: CanvasRenderingContext2D, anchor: AnchorMarker) {
  const [x, y] = mapPoint(anchor.xy[0], anchor.xy[1]);
  ctx.save();
  ctx.translate(x, y);
  ctx.fillStyle = anchor.visible ? '#059669' : anchor.mapped ? '#0f766e' : '#94a3b8';
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.rect(-5, -5, 10, 10);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = '#0f172a';
  ctx.font = 'bold 10px monospace';
  ctx.textAlign = 'center';
  ctx.fillText(`#${anchor.id}`, 0, -8);
  ctx.restore();
}

function drawSafetyStandoff(ctx: CanvasRenderingContext2D, target: PoolPoint, safeRadiusM = 0.24) {
  const [tx, ty] = mapPoint(target.x_m, target.y_m);
  const safePx = (safeRadiusM / radius) * innerRadius;
  ctx.save();
  ctx.setLineDash([5, 4]);
  ctx.strokeStyle = 'rgba(186, 107, 12, 0.55)';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.arc(tx, ty, safePx, 0, 2 * Math.PI);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.restore();
}

function drawCoastVector(ctx: CanvasRenderingContext2D, pose: CameraPose, velXY: [number, number] | null | undefined, tauTotal = 0.65) {
  if (!velXY) return;
  const speed = Math.hypot(velXY[0], velXY[1]);
  if (speed < 0.03) return;
  const endX = pose.x_m + velXY[0] * tauTotal;
  const endY = pose.y_m + velXY[1] * tauTotal;
  const [x0, y0] = mapPoint(pose.x_m, pose.y_m);
  const [x1, y1] = mapPoint(endX, endY);
  ctx.save();
  ctx.strokeStyle = '#e11d48';
  ctx.lineWidth = 2;
  ctx.setLineDash([4, 3]);
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = '#e11d48';
  ctx.beginPath();
  ctx.arc(x1, y1, 3.5, 0, 2 * Math.PI);
  ctx.fill();
  ctx.restore();
}

function PoolCanvas({
  history,
  pose,
  raw,
  target,
  anchors,
  velocityXY,
}: MapSnapshot & { history: TelemetryPoint[]; anchors: AnchorMarker[]; velocityXY?: [number, number] | null }) {
  const ref = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const ctx = ref.current?.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(2, 0, 0, 2, 0, 0);
    ctx.clearRect(0, 0, mapSize, mapSize);
    const water = ctx.createRadialGradient(190, 170, 30, center, center, innerRadius);
    water.addColorStop(0, '#f4fcff');
    water.addColorStop(1, '#e1f3fa');
    poolPath(ctx);
    ctx.fillStyle = water;
    ctx.fill();
    ctx.strokeStyle = '#87afc0';
    ctx.lineWidth = 1.3;
    ctx.stroke();

    ctx.save();
    poolPath(ctx);
    ctx.clip();
    ctx.strokeStyle = '#9fbac5';
    ctx.lineWidth = 1;
    ctx.setLineDash([4, 5]);
    ctx.beginPath();
    ctx.moveTo(center - innerRadius, center);
    ctx.lineTo(center + innerRadius, center);
    ctx.moveTo(center, center + innerRadius);
    ctx.lineTo(center, center - innerRadius);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.strokeStyle = grid;
    ctx.beginPath();
    ctx.arc(center, center, innerRadius / 2, 0, 2 * Math.PI);
    ctx.stroke();

    drawTrail(ctx, history, true);
    drawTrail(ctx, history, false);
    if (target) drawSafetyStandoff(ctx, target, 0.24);
    for (const anchor of anchors) drawAnchorMarker(ctx, anchor);
    ctx.restore();
    ctx.fillStyle = muted;
    ctx.font = '12px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('+Y', center, 28);
    ctx.fillText('+X', mapSize - 20, center + 4);
    ctx.fillText('−Y', center, mapSize - 20);
    ctx.fillText('−X', 20, center + 4);
    ctx.beginPath();
    ctx.arc(center, center, 2, 0, 2 * Math.PI);
    ctx.fill();

    if (target) drawMarker(ctx, target, copper, false);
    if (raw) drawMarker(ctx, raw, teal, true);
    if (pose) {
      drawCoastVector(ctx, pose, velocityXY);
      drawMarker(ctx, pose, blue, false);
    }
  }, [history, pose, raw, target, anchors, velocityXY]);

  return <canvas ref={ref} width={mapSize * 2} height={mapSize * 2} role="img" aria-label="원형 수조 지도. 수조 중심을 기준으로 보트와 목표의 위치, 앵커 태그 및 안전 이격반경을 표시합니다." className="aspect-square w-full" />;
}

function Sparkline({ series, factor = 1, history, title, unit, color }: {
  series: SeriesName; factor?: number; history: TelemetryPoint[]; title: string; unit: string; color: string;
}) {
  const ref = useRef<HTMLCanvasElement>(null);
  const origin = history.at(-1)?.t_ms ?? 0;
  const recentRows = useMemo(() => history.filter(row => row.t_ms >= origin - 30_000), [history, origin]);
  const values = useMemo(() => recentRows.flatMap(row => row[series] == null ? [] : [row[series] * factor]), [recentRows, series, factor]);
  const latest = values.at(-1) ?? null;
  const width = 336;
  const height = 90;

  useEffect(() => {
    const ctx = ref.current?.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(2, 0, 0, 2, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.strokeStyle = grid;
    ctx.lineWidth = 1;
    for (const y of [12, 43, 74]) {
      ctx.beginPath();
      ctx.moveTo(6, y);
      ctx.lineTo(width - 6, y);
      ctx.stroke();
    }
    if (values.length === 0) return;
    const lo = Math.min(0, ...values);
    const hi = Math.max(0, ...values);
    const span = hi - lo || 1;
    const first = recentRows[0].t_ms;
    const duration = origin - first || 1;
    ctx.beginPath();
    let previousTime: number | null = null;
    for (const row of recentRows) {
      const value = row[series];
      if (value === null) { previousTime = null; continue; }
      const x = 7 + (row.t_ms - first) / duration * (width - 14);
      const y = 74 - (value * factor - lo) / span * 62;
      if (previousTime === null || row.t_ms - previousTime > 1000) {
        ctx.moveTo(x, y);
        ctx.lineTo(x + 0.01, y);
      } else ctx.lineTo(x, y);
      previousTime = row.t_ms;
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.3;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.stroke();
  }, [series, factor, recentRows, origin, values, color]);

  return (
    <div className="min-w-0 rounded-xl border border-slate-200 bg-slate-50/70 p-3">
      <div className="flex items-baseline justify-between gap-2 text-sm">
        <h3 className="font-semibold text-slate-700">{title}</h3>
        <span className="font-mono text-sm tabular-nums" title="최근 기록값">{numberText(latest, 2, ` ${unit}`)}</span>
      </div>
      {values.length
        ? <canvas ref={ref} width={width * 2} height={height * 2} className="block h-20 w-full" role="img" aria-label={`${title} 최근 변화 그래프`} />
        : <div className="grid h-20 place-items-center text-xs text-slate-500">기록 대기</div>}
    </div>
  );
}

function Metric({ label, value }: { label: string; value: string }) {
  return <div className="min-w-0 rounded-lg bg-slate-50 p-3"><dt className="text-xs text-slate-600">{label}</dt><dd className="mt-1 break-words font-mono font-semibold tabular-nums text-slate-800">{value}</dd></div>;
}

export function LivePoolMap({ now }: { now: number }) {
  const [feed, setFeed] = useState<Feed | null>(null);
  const [unavailable, setUnavailable] = useState(false);
  const camOverlay = useSharedCameraStatus<CameraMapOverlay>(true).data;
  const mapFrozen = Boolean(camOverlay?.calibration?.map_frozen || camOverlay?.world_map?.map_frozen);
  const anchors = useMemo<AnchorMarker[]>(() => {
    const rawAnchors = camOverlay?.world_map?.anchors ?? {};
    const learned = camOverlay?.calibration?.learned_anchor_xy ?? {};
    return Object.values(rawAnchors)
      .map((a) => {
        const xy = learned[String(a.id)] ?? a.world_xy_m;
        if (!xy) return null;
        return { id: a.id, label: a.label, xy, visible: Boolean(a.visible), mapped: Boolean(a.mapped) };
      })
      .filter((x): x is AnchorMarker => x !== null);
  }, [camOverlay]);

  useEffect(() => {
    const lifecycle = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function poll() {
      const sentAt = performance.now();
      try {
        const response = await fetch('/api/telemetry', {
          cache: 'no-store',
          signal: AbortSignal.any([lifecycle.signal, AbortSignal.timeout(650)]),
        });
        if (!response.ok) throw new Error('텔레메트리 API 연결 실패');
        const data = parseTelemetry(await response.json());
        const receivedAt = performance.now();
        if (!lifecycle.signal.aborted) {
          setFeed({ data, receivedAt, roundTripMs: receivedAt - sentAt });
          setUnavailable(false);
        }
      } catch {
        if (!lifecycle.signal.aborted) setUnavailable(true);
      } finally {
        if (!lifecycle.signal.aborted) timer = setTimeout(() => void poll(), 200);
      }
    }
    void poll();
    return () => { lifecycle.abort(); clearTimeout(timer); };
  }, []);

  const elapsed = feed ? Math.max(0, now - feed.receivedAt) + feed.roundTripMs / 2 : 0;
  const data = feed?.data;
  const visionAge = data?.vision_age_ms != null && !unavailable ? data.vision_age_ms + elapsed : null;
  const imuAge = data?.imu_age_ms != null && !unavailable ? data.imu_age_ms + elapsed : null;
  const isPersistentFallback = Boolean(data && !unavailable && data.source === 'imu_fallback' && data.pose);
  const source: PoseSource = isPersistentFallback
    ? 'imu_fallback'
    : data && !unavailable
      ? currentPoseSource(data, visionAge, imuAge)
      : 'waiting';
  const freshVision = Boolean(data && !unavailable && visionAge !== null && visionAge < DISPLAY_MAX_AGE_MS);
  const pose = (isPersistentFallback || (freshVision && source !== 'stale' && source !== 'waiting')) ? data?.pose ?? null : null;
  const raw = freshVision && data?.source !== 'stale' ? data?.raw_pose ?? null : null;
  const target =
    data && !unavailable && data.target && (freshVision || isPersistentFallback || data.source !== 'waiting')
      ? data.target
      : null;
  const history = data?.history ?? emptyHistory;
  let status = sourceLabels[source];
  if (source === 'stale' && raw) status = '예측 만료 · 카메라 관측';
  if (unavailable) status = '텔레메트리 연결 끊김';
  const stateRows = data?.recording.state_rows ?? 0;
  const transitionRows = data?.recording.transition_rows ?? 0;
  const outsidePool = [pose, target].some(item => item && Math.hypot(item.x_m, item.y_m) > radius + 0.01);

  return (
    <section className="overflow-hidden rounded-2xl border border-slate-200 bg-white shadow-sm" aria-label="실시간 주행 텔레메트리">
      <div className="flex flex-wrap items-center justify-between gap-3 border-b border-slate-200 px-5 py-4">
        <div>
          <h2 className="text-lg font-bold text-slate-900">수조 지도와 센서 동기화</h2>
          <p className="mt-0.5 text-xs text-slate-600">지름 {(2 * radius).toFixed(2)} m · 수조 중심 원점 · 단위 m</p>
        </div>
        <div className="flex flex-wrap gap-2 text-xs font-semibold">
          {mapFrozen && <span className="rounded-full bg-emerald-100 px-3 py-1.5 text-emerald-900">MAP FROZEN</span>}
          {!unavailable && data && <span data-testid="telemetry-mode" className="rounded-full bg-slate-100 px-3 py-1.5 text-slate-700">{data.mode === 'mock' ? '모의 중계' : '실물 중계'}</span>}
          <span data-testid="vision-status" className={`rounded-full px-3 py-1.5 ${pose ? 'bg-teal-50 text-teal-800' : 'bg-amber-50 text-amber-900'}`}>{status}</span>
        </div>
      </div>

      <div className="grid gap-5 p-5 md:grid-cols-[minmax(0,1fr)_minmax(0,1fr)] xl:grid-cols-[minmax(0,1.05fr)_minmax(0,1fr)_minmax(0,0.9fr)]">
        <div className="min-w-0">
          <div className="mx-auto max-w-[29rem] rounded-xl border border-slate-200 bg-[#f7fbfd]">
            <PoolCanvas history={history} pose={pose} raw={raw} target={target} anchors={anchors} velocityXY={data?.velocity_xy_mps} />
          </div>
          <div className="mt-3 flex flex-wrap justify-center gap-x-4 gap-y-1 text-xs font-medium">
            <span className="text-blue-800">▶ 추정 위치</span><span className="text-rose-700">--- 예측 활주</span><span className="text-amber-800">● 목표 (◌ 0.24m)</span><span className="text-emerald-800">■ 바닥 태그</span>
          </div>
          <span className="sr-only" data-testid="vision-boat">{pose ? coordinateText(pose) : ''}</span>
          <span className="sr-only" data-testid="vision-target">{target ? coordinateText(target) : ''}</span>
          {outsidePool && <p className="mt-2 text-xs font-semibold text-amber-900">관측 좌표가 수조 경계 밖입니다. 기준 태그와 보정을 확인하세요.</p>}
        </div>
        <div className="min-w-0">
          <h3 className="mb-3 text-sm font-bold text-slate-900">현재 위치와 샘플 상태</h3>
          <dl className="grid grid-cols-2 gap-2">
            <Metric label="보트 XY" value={coordinateText(pose)} />
            <Metric label="목표 XY" value={coordinateText(target)} />
            <Metric label="방향" value={numberText(pose?.yaw_deg, 1, '°')} />
            <Metric label="각속도" value={numberText(pose?.yaw_rate_dps, 1, ' °/s')} />
            <Metric label="속도" value={numberText(pose?.speed_mps, 3, ' m/s')} />
            <Metric label="카메라 XY" value={coordinateText(raw)} />
            <Metric label="카메라 경과" value={ageText(visionAge)} />
            <Metric label="IMU 경과" value={ageText(imuAge)} />
            <Metric label="카메라·IMU 시각 차이" value={numberText(pose && imuAge !== null && imuAge < 250 ? data?.skew_ms : null, 0, ' ms')} />
            <Metric label="위치 보정량" value={numberText(pose && data?.position_residual_m != null ? data.position_residual_m * 100 : null, 1, ' cm')} />
            <Metric label="위치 불확실성(σ)" value={numberText(data?.pos_sigma_m != null ? data.pos_sigma_m * 100 : null, 1, ' cm')} />
            <Metric label="방향 보정량" value={numberText(pose ? data?.yaw_residual_deg : null, 1, '°')} />
          </dl>
        </div>
        <div className="min-w-0 md:col-span-2 xl:col-span-1">
          <h3 className="mb-3 text-sm font-bold text-slate-900">최근 기록 <span className="ml-1 text-xs font-normal text-slate-500">최대 30초</span></h3>
          <div className="grid gap-2 sm:grid-cols-3 xl:grid-cols-1">
            <Sparkline series="speed_mps" history={history} title="속도" unit="m/s" color={blue} />
            <Sparkline series="position_residual_m" factor={100} history={history} title="위치 보정량" unit="cm" color={teal} />
            <Sparkline series="throttle_pct" history={history} title="적용 추력" unit="%" color={copper} />
          </div>
        </div>
      </div>

      <div className="flex flex-wrap items-center justify-between gap-3 border-t border-slate-200 bg-slate-50 px-5 py-3">
        <div className="text-sm text-slate-600">저장 상태 <strong data-testid="telemetry-state-count" className="text-slate-900">{stateRows}</strong>행 · 상태 전이 <strong data-testid="telemetry-transition-count" className="text-slate-900">{transitionRows}</strong>행</div>
        <div className="flex flex-wrap gap-2">
          {[
            { count: stateRows, name: '주행 상태 CSV', href: '/api/telemetry.csv' },
            { count: transitionRows, name: '상태·행동·결과 CSV', href: '/api/transitions.csv' },
          ].map(item => !unavailable && item.count > 0
            ? <a key={item.href} href={item.href} download className="rounded-md border border-slate-300 bg-white px-3 py-1.5 text-sm font-semibold text-blue-800 hover:bg-blue-50">{item.name} 내려받기</a>
            : <button key={item.href} type="button" disabled className="cursor-not-allowed rounded-md border border-slate-200 bg-white px-3 py-1.5 text-sm text-slate-500">{item.name} 내려받기</button>)}
        </div>
      </div>
    </section>
  );
}
