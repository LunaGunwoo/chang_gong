export interface GamepadButtonLike {
  readonly pressed: boolean;
  readonly value: number;
}

export interface GamepadLike {
  readonly id: string;
  readonly index: number;
  readonly connected: boolean;
  readonly mapping: string;
  readonly axes: readonly number[];
  readonly buttons: readonly GamepadButtonLike[];
}

export interface XboxControlLimits {
  minForwardPct: number;
  maxForwardPct: number;
  reverseSupported: boolean;
  minReversePct: number;
  maxReversePct: number;
  maxSteerDeg: number;
  reversePulse?: boolean;
  pulseActive?: boolean;
}

export interface XboxGamepadReading {
  connected: boolean;
  id: string;
  throttlePct: number;
  rudderDeg: number;
  steerNorm: number;
  forwardTrigger: number;
  reverseTrigger: number;
  armPressed: boolean;
  stopPressed: boolean;
  boostDownPressed: boolean;
  boostUpPressed: boolean;
  active: boolean;
}

export const EMPTY_XBOX_READING: XboxGamepadReading = {
  connected: false,
  id: '',
  throttlePct: 0,
  rudderDeg: 0,
  steerNorm: 0,
  forwardTrigger: 0,
  reverseTrigger: 0,
  armPressed: false,
  stopPressed: false,
  boostDownPressed: false,
  boostUpPressed: false,
  active: false,
};

const STICK_DEADZONE = 0.14;
const TRIGGER_DEADZONE = 0.08;
const IGNORED_DEVICE_RE = /fake-mouse|mouce-library|mouse|keyboard|touchpad/i;

function clamp(val: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, val));
}

function rescaleStick(raw: number): number {
  if (!Number.isFinite(raw)) return 0;
  const clamped = clamp(raw, -1, 1);
  const mag = Math.abs(clamped);
  if (mag <= STICK_DEADZONE) return 0;
  return Math.sign(clamped) * ((mag - STICK_DEADZONE) / (1 - STICK_DEADZONE));
}

function rescaleTrigger(raw: number): number {
  if (!Number.isFinite(raw)) return 0;
  const clamped = clamp(raw, 0, 1);
  if (clamped <= TRIGGER_DEADZONE) return 0;
  return (clamped - TRIGGER_DEADZONE) / (1 - TRIGGER_DEADZONE);
}

function buttonValue(gp: GamepadLike, index: number): number {
  const btn = gp.buttons[index];
  if (!btn || !Number.isFinite(btn.value)) return 0;
  return clamp(btn.value, 0, 1);
}

function buttonPressed(gp: GamepadLike, index: number): boolean {
  return Boolean(gp.buttons[index]?.pressed);
}

function rankGamepad(gp: GamepadLike): number {
  let score = 0;
  if (/xbox|045e|xinput|360|one|series/i.test(gp.id)) score += 4;
  if (gp.mapping === 'standard') score += 2;
  if (gp.buttons.length >= 16) score += 1;
  return score;
}

/**
 * Selects the best physical gamepad while ignoring virtual pointer/mouse devices.
 */
export function selectXboxGamepad(
  gamepads: readonly (GamepadLike | null | undefined)[]
): GamepadLike | null {
  let best: GamepadLike | null = null;
  let bestScore = -1;
  for (const gp of gamepads) {
    if (!gp || !gp.connected) continue;
    if (IGNORED_DEVICE_RE.test(gp.id || '')) continue;
    if (gp.mapping !== 'standard' && (gp.buttons.length < 8 || gp.axes.length < 2)) continue;
    const score = rankGamepad(gp);
    if (score > bestScore) {
      best = gp;
      bestScore = score;
    }
  }
  return best;
}

/**
 * Maps an Xbox/standard gamepad snapshot into proportional ESP32-safe drive commands.
 */
export function readXboxGamepad(
  gp: GamepadLike | null,
  limits: XboxControlLimits
): XboxGamepadReading {
  if (!gp || !gp.connected) {
    return EMPTY_XBOX_READING;
  }

  let steerNorm = rescaleStick(gp.axes[0] ?? 0);
  if (steerNorm === 0) {
    const left = buttonPressed(gp, 14);
    const right = buttonPressed(gp, 15);
    if (left && !right) steerNorm = -1;
    else if (right && !left) steerNorm = 1;
  }

  const maxSteer = Math.min(35, Math.max(0, Math.round(limits.maxSteerDeg)));
  const rudderDeg = steerNorm === 0 ? 0 : Math.round(-steerNorm * maxSteer);

  const forwardTrigger = clamp(
    Math.max(buttonValue(gp, 7), buttonPressed(gp, 12) ? 1 : 0),
    0,
    1
  );
  const reverseTrigger = clamp(
    Math.max(buttonValue(gp, 6), buttonPressed(gp, 13) ? 1 : 0),
    0,
    1
  );

  const fwdEffort = rescaleTrigger(forwardTrigger);
  const revEffort = rescaleTrigger(reverseTrigger);

  const minFwd = clamp(Math.round(limits.minForwardPct), 1, 100);
  const maxFwd = clamp(Math.round(Math.max(minFwd, limits.maxForwardPct)), minFwd, 100);
  const minRev = clamp(Math.round(limits.minReversePct), 1, 100);
  const maxRev = clamp(Math.round(Math.max(minRev, limits.maxReversePct)), minRev, 100);

  let throttlePct = 0;
  if (fwdEffort > 0 && revEffort > 0) {
    throttlePct = 0;
  } else if (fwdEffort > 0) {
    throttlePct = Math.round(minFwd + fwdEffort * (maxFwd - minFwd));
  } else if (revEffort > 0 && limits.reverseSupported) {
    const rawRev = Math.round(minRev + revEffort * (maxRev - minRev));
    throttlePct = !limits.reversePulse || limits.pulseActive !== false ? -rawRev : 0;
  }

  const active =
    throttlePct !== 0 ||
    rudderDeg !== 0 ||
    fwdEffort > 0 ||
    revEffort > 0 ||
    steerNorm !== 0;

  return {
    connected: true,
    id: gp.id || 'Xbox 컨트롤러',
    throttlePct,
    rudderDeg,
    steerNorm,
    forwardTrigger,
    reverseTrigger,
    armPressed: buttonPressed(gp, 0) || buttonPressed(gp, 9),
    stopPressed: buttonPressed(gp, 1),
    boostDownPressed: buttonPressed(gp, 4),
    boostUpPressed: buttonPressed(gp, 5),
    active,
  };
}
