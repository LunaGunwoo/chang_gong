import { spawn } from 'node:child_process';
import { readFile, access } from 'node:fs/promises';
import { createServer } from 'node:net';
import { dirname, resolve } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';

const cwd = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const children = new Set();
let stopping = false;
function stop(code = 0) {
  if (stopping) return;
  stopping = true;
  process.exitCode = code;
  for (const child of children) child.kill('SIGTERM');
}
function run(command, args, env = process.env) {
  const child = spawn(command, args, { cwd, env, stdio: 'inherit' });
  children.add(child);
  child.on('error', error => {
    console.error(error.message);
    stop(1);
  });
  child.on('exit', (code, signal) => {
    children.delete(child);
    if (!stopping && (code !== 0 || signal)) {
      console.error(`${command} exited during the live session`);
    }
    stop(code ?? (signal ? 1 : 0));
  });
  return child;
}
process.on('SIGINT', () => stop());
process.on('SIGTERM', () => stop());

function port(raw, fallback) {
  if (raw === undefined) return fallback;
  if (!/^\d+$/.test(raw) || Number(raw) < 1 || Number(raw) > 65535) {
    throw new Error('VISIONBOAT_WEB_PORT and VISIONBOAT_API_PORT must be valid port numbers');
  }
  return Number(raw);
}

function ensureFree(portNumber) {
  return new Promise((resolve, reject) => {
    const socket = createServer();
    socket.once('error', () => reject(new Error(`127.0.0.1:${portNumber} is already in use`)));
    socket.listen(portNumber, '127.0.0.1', () => socket.close(resolve));
  });
}

async function getJson(base, path) {
  const response = await fetch(base + path, { signal: AbortSignal.timeout(700), redirect: 'error' });
  if (!response.ok) throw new Error(`Gateway ${path} returned HTTP ${response.status}`);
  return response.json();
}

async function gatewayReady(base, retries) {
  for (let attempt = 0; attempt < retries && !stopping; attempt++) {
    let config;
    try {
      const health = await getJson(base, '/api/health');
      if (health.status === 'ok') config = await getJson(base, '/api/connection');
    } catch (error) {
      if (attempt + 1 === retries) throw new Error(`Gateway unavailable at ${base}: ${error.message}`);
    }
    if (config) {
      if (config.mode !== 'esp32' || config.configured !== true) {
        throw new Error('Live mode requires a Pi gateway configured for ESP32');
      }
      await getJson(base, '/api/telemetry');
      return;
    }
    if (attempt + 1 < retries) await delay(350);
  }
  throw new Error('No live gateway response');
}

async function waitForWeb(base) {
  for (let attempt = 0; attempt < 25 && !stopping; attempt++) {
    try {
      if ((await getJson(base, '/api/health')).status === 'ok') return;
    } catch {
      // Vite may still be compiling its configuration.
    }
    await delay(150);
  }
  throw new Error('The dashboard did not become ready');
}

async function main() {
  const { values } = parseArgs({ options: {
    calibration: { type: 'string' },
    camera: { type: 'string', default: '0' },
    pi: { type: 'string' },
    'target-tag': { type: 'string' },
    'target-tag-height-m': { type: 'string' },
    'min-fixed-tags': { type: 'string', default: '2' },
    hz: { type: 'string', default: '10' },
    model: { type: 'string' },
    device: { type: 'string' },
    imgsz: { type: 'string' },
    confidence: { type: 'string' },
    help: { type: 'boolean' },
  } });
  if (values.help) {
    console.log('npm run live -- --calibration <file> [--camera 0] [--pi user@tailscale-ip] [--target-tag 20 | --model model.pt] [--target-tag-height-m 0] [--min-fixed-tags 2]');
    console.log('VISIONBOAT_API_PORT=8794 VISIONBOAT_WEB_PORT=3013 VISIONBOAT_VISION_PYTHON=python3');
    return;
  }
  if (!values.calibration) throw new Error('a measured --calibration file is required');
  if (values.model && values['target-tag'] !== undefined) throw new Error('select a target tag or a model');
  const calibrationFile = resolve(process.cwd(), values.calibration);
  const calibration = JSON.parse(await readFile(calibrationFile, 'utf-8'));
  if (!calibration.frame_size_px || !calibration.camera_matrix || !calibration.world_tags ||
      Object.keys(calibration.world_tags).length < Number(values['min-fixed-tags']) || !calibration.boat?.tag_size_m) {
    throw new Error('calibration is incomplete; fill measured tags and camera intrinsics first');
  }
  if (!/^\d+$/.test(values.camera) || !/^[1-9]\d*$/.test(values['min-fixed-tags'])) {
    throw new Error('invalid camera index or tag count');
  }
  const apiPort = port(process.env.VISIONBOAT_API_PORT, 8794);
  const webPort = port(process.env.VISIONBOAT_WEB_PORT, 3013);
  if (apiPort === webPort) throw new Error('API and browser ports must be different');
  const base = `http://127.0.0.1:${apiPort}`;
  await ensureFree(webPort);
  if (values.pi) {
    if (!/^(?:[a-zA-Z_][\w.-]*@)?[\w][\w.-]*$/.test(values.pi)) throw new Error('invalid Pi SSH destination');
    await ensureFree(apiPort);
    run('ssh', ['-N', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
      '-o', 'ConnectTimeout=4', '-o', 'ExitOnForwardFailure=yes',
      '-L', `127.0.0.1:${apiPort}:127.0.0.1:${apiPort}`, '--', values.pi]);
  }
  await gatewayReady(base, values.pi ? 15 : 1);
  if (stopping) return;
  const visionArgs = ['-u', 'vision/publish.py', '--calibration', calibrationFile, '--api-port', String(apiPort)];
  for (const option of ['camera', 'target-tag', 'target-tag-height-m', 'min-fixed-tags', 'hz', 'device', 'imgsz', 'confidence']) {
    if (values[option] !== undefined) visionArgs.push(`--${option}`, values[option]);
  }
  if (values.model) {
    const model = resolve(process.cwd(), values.model);
    await access(model);
    visionArgs.push('--model', model);
  }
  if (stopping) return;
  run(process.execPath, ['node_modules/vite/bin/vite.js'], {
    ...process.env, VISIONBOAT_WEB_PORT: String(webPort), VISIONBOAT_API_PORT: String(apiPort),
  });
  const webBase = `http://127.0.0.1:${webPort}`;
  await waitForWeb(webBase);
  if (stopping) return;
  run(process.env.VISIONBOAT_VISION_PYTHON || 'python3', visionArgs);
  console.log(`Live dashboard: ${webBase}/#api`);
}

try {
  await main();
} catch (error) {
  console.error(error.message);
  stop(1);
}
