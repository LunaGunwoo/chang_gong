import assert from 'node:assert/strict';
import test from 'node:test';
import {
  readXboxGamepad,
  selectXboxGamepad,
  type GamepadButtonLike,
  type GamepadLike,
  type XboxControlLimits,
} from './xboxGamepad';

function makeButtons(overrides: Record<number, Partial<GamepadButtonLike>> = {}): GamepadButtonLike[] {
  const buttons: GamepadButtonLike[] = Array.from({ length: 17 }, () => ({ pressed: false, value: 0 }));
  for (const [idxStr, patch] of Object.entries(overrides)) {
    const idx = Number(idxStr);
    const val = patch.value ?? (patch.pressed ? 1 : 0);
    buttons[idx] = { pressed: patch.pressed ?? val > 0.5, value: val };
  }
  return buttons;
}

function makePad(overrides: Partial<GamepadLike> = {}): GamepadLike {
  return {
    id: 'Xbox Wireless Controller (STANDARD GAMEPAD Vendor: 045e Product: 02fd)',
    index: 0,
    connected: true,
    mapping: 'standard',
    axes: [0, 0, 0, 0],
    buttons: makeButtons(),
    ...overrides,
  };
}

const DEFAULT_LIMITS: XboxControlLimits = {
  minForwardPct: 70,
  maxForwardPct: 100,
  reverseSupported: true,
  minReversePct: 70,
  maxReversePct: 90,
  maxSteerDeg: 30,
  reversePulse: false,
  pulseActive: true,
};

test('selectXboxGamepad ignores virtual fake-mouse devices and picks Xbox controller', () => {
  const fakeMouse = makePad({ id: 'mouce-library-fake-mouse', mapping: '', axes: [0, 0], buttons: makeButtons() });
  const xbox = makePad({ index: 1 });
  assert.equal(selectXboxGamepad([fakeMouse]), null);
  assert.equal(selectXboxGamepad([null, fakeMouse, xbox]), xbox);
});

test('readXboxGamepad zeroes small stick and trigger noise inside deadzones', () => {
  const gp = makePad({
    axes: [0.1, -0.05, 0, 0],
    buttons: makeButtons({ 6: { value: 0.05 }, 7: { value: 0.05 } }),
  });
  const out = readXboxGamepad(gp, DEFAULT_LIMITS);
  assert.equal(out.connected, true);
  assert.equal(out.throttlePct, 0);
  assert.equal(out.rudderDeg, 0);
  assert.equal(out.active, false);
});

test('readXboxGamepad maps left stick steering polarity and proportional angle cleanly', () => {
  const fullLeft = readXboxGamepad(makePad({ axes: [-1, 0, 0, 0] }), DEFAULT_LIMITS);
  assert.equal(fullLeft.rudderDeg, 30);

  const fullRight = readXboxGamepad(makePad({ axes: [1, 0, 0, 0] }), DEFAULT_LIMITS);
  assert.equal(fullRight.rudderDeg, -30);

  const halfRight = readXboxGamepad(makePad({ axes: [0.57, 0, 0, 0] }), DEFAULT_LIMITS);
  assert.equal(halfRight.rudderDeg, -15);
});

test('readXboxGamepad maps RT/LT proportionally above ESP32 min throttle and guards dual press', () => {
  const lightRt = readXboxGamepad(
    makePad({ buttons: makeButtons({ 7: { pressed: false, value: 0.12 } }) }),
    DEFAULT_LIMITS
  );
  assert.ok(lightRt.throttlePct >= 70 && lightRt.throttlePct <= 73);

  const fullRt = readXboxGamepad(
    makePad({ buttons: makeButtons({ 7: { pressed: true, value: 1.0 } }) }),
    DEFAULT_LIMITS
  );
  assert.equal(fullRt.throttlePct, 100);

  const fullLt = readXboxGamepad(
    makePad({ buttons: makeButtons({ 6: { pressed: true, value: 1.0 } }) }),
    DEFAULT_LIMITS
  );
  assert.equal(fullLt.throttlePct, -90);

  const pulseRestLt = readXboxGamepad(
    makePad({ buttons: makeButtons({ 6: { pressed: true, value: 1.0 } }) }),
    { ...DEFAULT_LIMITS, reversePulse: true, pulseActive: false }
  );
  assert.equal(pulseRestLt.throttlePct, 0);

  const bothPressed = readXboxGamepad(
    makePad({ buttons: makeButtons({ 6: { value: 0.8 }, 7: { value: 0.9 } }) }),
    DEFAULT_LIMITS
  );
  assert.equal(bothPressed.throttlePct, 0);
});

test('readXboxGamepad supports D-Pad driving and discrete A/B/LB/RB actions', () => {
  const dpadDrive = readXboxGamepad(
    makePad({
      buttons: makeButtons({
        0: { pressed: true },
        1: { pressed: true },
        4: { pressed: true },
        5: { pressed: true },
        12: { pressed: true },
        14: { pressed: true },
      }),
    }),
    DEFAULT_LIMITS
  );
  assert.equal(dpadDrive.throttlePct, 100);
  assert.equal(dpadDrive.rudderDeg, 30);
  assert.equal(dpadDrive.armPressed, true);
  assert.equal(dpadDrive.stopPressed, true);
  assert.equal(dpadDrive.boostDownPressed, true);
  assert.equal(dpadDrive.boostUpPressed, true);
});
