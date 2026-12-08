import { useEffect, useRef, useState } from 'react';
import {
  EMPTY_XBOX_READING,
  readXboxGamepad,
  selectXboxGamepad,
  type GamepadLike,
  type XboxControlLimits,
  type XboxGamepadReading,
} from '../utils/xboxGamepad';

export interface UseXboxGamepadOptions {
  limits: XboxControlLimits;
  onArm: () => void;
  onEmergencyStop: () => void;
  onThrottleStep: (deltaPct: number) => void;
}

function quantize(val: number): number {
  return Math.round(val * 20) / 20;
}

function sameReading(a: XboxGamepadReading, b: XboxGamepadReading): boolean {
  return (
    a.connected === b.connected &&
    a.id === b.id &&
    a.throttlePct === b.throttlePct &&
    a.rudderDeg === b.rudderDeg &&
    a.active === b.active &&
    a.armPressed === b.armPressed &&
    a.stopPressed === b.stopPressed &&
    a.boostDownPressed === b.boostDownPressed &&
    a.boostUpPressed === b.boostUpPressed &&
    quantize(a.steerNorm) === quantize(b.steerNorm) &&
    quantize(a.forwardTrigger) === quantize(b.forwardTrigger) &&
    quantize(a.reverseTrigger) === quantize(b.reverseTrigger)
  );
}

export function useXboxGamepad(options: UseXboxGamepadOptions): XboxGamepadReading {
  const [reading, setReading] = useState<XboxGamepadReading>(EMPTY_XBOX_READING);

  const limitsRef = useRef(options.limits);
  const onArmRef = useRef(options.onArm);
  const onStopRef = useRef(options.onEmergencyStop);
  const onStepRef = useRef(options.onThrottleStep);
  const prevEdgesRef = useRef({ arm: false, stop: false, down: false, up: false });

  limitsRef.current = options.limits;
  onArmRef.current = options.onArm;
  onStopRef.current = options.onEmergencyStop;
  onStepRef.current = options.onThrottleStep;

  useEffect(() => {
    const clearReading = () => {
      prevEdgesRef.current = { arm: false, stop: false, down: false, up: false };
      setReading((prev) => (sameReading(prev, EMPTY_XBOX_READING) ? prev : EMPTY_XBOX_READING));
    };

    const poll = () => {
      if (typeof navigator === 'undefined' || typeof navigator.getGamepads !== 'function') {
        clearReading();
        return;
      }
      if (typeof document !== 'undefined' && document.hidden) {
        clearReading();
        return;
      }
      const list = Array.from(navigator.getGamepads() ?? []) as (GamepadLike | null)[];
      const gp = selectXboxGamepad(list);
      if (!gp) {
        clearReading();
        return;
      }

      const next = readXboxGamepad(gp, limitsRef.current);
      const prevEdges = prevEdgesRef.current;

      if (next.stopPressed && !prevEdges.stop) {
        onStopRef.current();
      } else if (next.armPressed && !prevEdges.arm) {
        onArmRef.current();
      }
      if (next.boostDownPressed && !prevEdges.down) {
        onStepRef.current(-5);
      }
      if (next.boostUpPressed && !prevEdges.up) {
        onStepRef.current(5);
      }

      prevEdgesRef.current = {
        arm: next.armPressed,
        stop: next.stopPressed,
        down: next.boostDownPressed,
        up: next.boostUpPressed,
      };

      setReading((prev) => (sameReading(prev, next) ? prev : next));
    };

    poll();
    const timer = setInterval(poll, 50);
    window.addEventListener('gamepadconnected', poll);
    window.addEventListener('gamepaddisconnected', poll);
    window.addEventListener('blur', clearReading);
    document.addEventListener('visibilitychange', poll);

    return () => {
      clearInterval(timer);
      window.removeEventListener('gamepadconnected', poll);
      window.removeEventListener('gamepaddisconnected', poll);
      window.removeEventListener('blur', clearReading);
      document.removeEventListener('visibilitychange', poll);
    };
  }, []);

  return reading;
}
