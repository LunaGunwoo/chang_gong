#!/usr/bin/env python3
"""Run the Pan-Tilt HAT driver over a single local or SSH stdin/stdout stream.

Send one JSON command per line and read its reply before sending the next:
  {"pan_deg": 90.0, "tilt_deg": 90.0}
  {"pan_deg": 94.0, "tilt_deg": 90.0, "axis": "pan"}
  {"op": "release"}

The default backend simulates motion. Hardware mode requires i2ctransfer, access
to /dev/i2c-1, and a local JSON file containing the measured pan/tilt limits.
Hardware mode supports the PCA9685 + TSL2591 board identified on the project Pi.
Valid position commands renew the idle timer; repeat a position to keep holding
it. An explicit release, idle timeout, or closed input disables servo PWM.
"""

import argparse
import fcntl
import json
import os
import selectors
import signal
import subprocess
import sys
import time
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass
from pathlib import Path


MAX_COMMAND_BYTES = 1024
PCA_ADDRESS = 0x40
MODE1 = 0x00
MODE2 = 0x01
PRESCALE = 0xFE
TILT_REGISTER = 0x06  # S0
PAN_REGISTER = 0x0A  # S1
SLEEP = 0x10
AUTO_INCREMENT = 0x20
RESTART = 0x80
FULL_OFF = 0x10
SERVO_PRESCALE = 121  # 50 Hz with the PCA9685's nominal 25 MHz oscillator


def angle(value):
    if type(value) not in (int, float) or not 0 <= value <= 180:
        raise ValueError("angles must be finite numbers between 0 and 180 degrees")
    return float(value)


@dataclass(frozen=True)
class Limits:
    pan_min_deg: float = 65.0
    pan_max_deg: float = 135.0
    tilt_min_deg: float = 75.0
    tilt_max_deg: float = 105.0

    @classmethod
    def from_file(cls, path, *, require_all):
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError("limits must be a JSON object")
        required = cls.__dataclass_fields__
        if require_all and not required.keys() <= data.keys():
            missing = ", ".join(sorted(required.keys() - data.keys()))
            raise ValueError(f"missing measured limits: {missing}")
        limits = cls(**{name: angle(data[name]) for name in required if name in data})
        if limits.pan_min_deg >= limits.pan_max_deg or limits.tilt_min_deg >= limits.tilt_max_deg:
            raise ValueError("min must be less than max for each axis")
        return limits

    def position(self, command):
        if not isinstance(command, dict) or set(command) != {"pan_deg", "tilt_deg"}:
            raise ValueError("expected pan_deg and tilt_deg or an op: release command")
        pan, tilt = angle(command["pan_deg"]), angle(command["tilt_deg"])
        if not self.pan_min_deg <= pan <= self.pan_max_deg:
            raise ValueError("pan is outside configured limits")
        if not self.tilt_min_deg <= tilt <= self.tilt_max_deg:
            raise ValueError("tilt is outside configured limits")
        return pan, tilt


class SimulatedOutput:
    def __init__(self):
        self.position = None

    def set_position(self, pan, tilt, *, axis="both"):
        self.position = pan, tilt

    def release(self):
        self.position = None


class I2cTransport:
    @staticmethod
    def read(address, register, count=1):
        result = subprocess.run(
            ["i2ctransfer", "-y", "1", f"w1@{address:#x}", hex(register), f"r{count}"],
            check=True, capture_output=True, text=True, timeout=0.5,
        )
        values = tuple(int(item, 16) for item in result.stdout.split())
        if len(values) != count:
            raise RuntimeError("incorrect I²C register read length")
        return values

    @staticmethod
    def write(address, register, *values):
        subprocess.run(
            ["i2ctransfer", "-y", "1", f"w{1 + len(values)}@{address:#x}",
             hex(register), *(hex(value) for value in values)],
            check=True, capture_output=True, text=True, timeout=0.5,
        )


class Pca9685Output:
    def __init__(self, transport):
        self.transport = transport
        self.original = None

    def read(self, register):
        return self.transport.read(PCA_ADDRESS, register)[0]

    def write(self, register, *values):
        self.transport.write(PCA_ADDRESS, register, *values)

    def outputs_off(self):
        return all(self.read(register) & FULL_OFF for register in range(0x09, 0x46, 4))

    def other_outputs_off(self):
        return all(self.read(register) & FULL_OFF for register in range(0x11, 0x46, 4))

    def setup(self):
        if self.transport.read(0x29, 0xB2) != (0x50,):
            raise RuntimeError("Pan-Tilt HAT identification failed; no outputs were changed")
        mode, mode2, scale = self.read(MODE1), self.read(MODE2), self.read(PRESCALE)
        idle_ok = (mode, mode2, scale) == (0x11, 0x04, 0x1E) and self.outputs_off()
        # Recover if a prior run exited abnormally while holding our own 50 Hz servo config on S0/S1.
        stale_self = (mode, mode2, scale) == (0x21, 0x04, SERVO_PRESCALE) and self.other_outputs_off()
        if not idle_ok and not stale_self:
            raise RuntimeError("PCA9685 is not in its expected idle state; no outputs were changed")
        if stale_self:
            self.original = (0x11, 0x1E, (0, 0, 0, FULL_OFF, 0, 0, 0, FULL_OFF))
            return
        original_axes = tuple(self.read(reg) for reg in range(TILT_REGISTER, PAN_REGISTER + 4))
        self.original = mode, scale, original_axes
        self.write(MODE1, mode | AUTO_INCREMENT)
        self.write(PRESCALE, SERVO_PRESCALE)
        self.write(MODE1, (mode | AUTO_INCREMENT) & ~SLEEP)
        time.sleep(0.005)
        if self.read(PRESCALE) != SERVO_PRESCALE or self.read(MODE1) != 0x21:
            raise RuntimeError("PWM controller did not start at the requested frequency")

    @staticmethod
    def pulse(angle_deg):
        pulse_us = 501 + angle_deg * (2000 / 180)
        count = round(25 * pulse_us / (SERVO_PRESCALE + 1))
        return 0, 0, count & 0xFF, count >> 8

    def set_position(self, pan, tilt, *, axis="both"):
        if self.original is None:
            self.setup()
        if axis == "pan":
            register, values = PAN_REGISTER, self.pulse(pan)
        elif axis == "tilt":
            register, values = TILT_REGISTER, self.pulse(tilt)
        else:
            register, values = TILT_REGISTER, self.pulse(tilt) + self.pulse(pan)
        self.write(register, *values)
        if self.transport.read(PCA_ADDRESS, register, len(values)) != values:
            raise RuntimeError("servo position register read-back mismatch")

    def release(self):
        if self.original is None:
            return
        mode, scale, original_axes = self.original
        # Disable both axes independently even if one write fails.
        try:
            self.write(TILT_REGISTER + 3, FULL_OFF)
        finally:
            self.write(PAN_REGISTER + 3, FULL_OFF)
        self.write(MODE1, self.read(MODE1) | AUTO_INCREMENT)
        self.write(TILT_REGISTER, *original_axes)
        time.sleep(0.025)
        self.write(MODE1, mode | AUTO_INCREMENT)
        self.write(PRESCALE, scale)
        self.write(MODE1, mode)
        if self.read(MODE1) & RESTART:
            self.write(PAN_REGISTER + 3, original_axes[-1])
            if self.read(MODE1) & RESTART and self.outputs_off():
                try:
                    self.write(MODE1, mode & ~SLEEP)
                    time.sleep(0.005)
                    self.write(MODE1, (mode & ~SLEEP) | RESTART)
                    time.sleep(0.010)
                finally:
                    self.write(MODE1, mode)
        if self.read(MODE1) != mode or self.read(PRESCALE) != scale or not self.outputs_off():
            raise RuntimeError("could not verify the original PWM-off state")
        self.original = None


@contextmanager
def hardware_lock():
    fd = os.open("/tmp/boat-pantilt-i2c1-0x40.lock", os.O_CREAT | os.O_RDONLY | os.O_NOFOLLOW, 0o644)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("another boat pan-tilt driver is using the board") from exc
        yield
    finally:
        os.close(fd)


def reply(fd, message):
    data = (json.dumps(message, ensure_ascii=True, separators=(",", ":")) + "\n").encode()
    if os.write(fd, data) != len(data):
        raise OSError("could not send a full pan-tilt reply")


def serve(input_fd, output_fd, driver, limits, idle_s):
    buffer = bytearray()
    deadline = None
    os.set_blocking(output_fd, False)
    try:
        with selectors.SelectSelector() as selector:
            selector.register(input_fd, selectors.EVENT_READ)
            while True:
                now = time.monotonic()
                if deadline is not None and now >= deadline:
                    driver.release()
                    deadline = None
                timeout = None if deadline is None else max(0, deadline - now)
                if not selector.select(timeout):
                    continue
                data = os.read(input_fd, 4096)
                if not data:
                    if buffer:
                        reply(output_fd, {"ok": False, "error": "unterminated command"})
                    break
                buffer.extend(data)
                while (end := buffer.find(b"\n")) >= 0:
                    line = bytes(buffer[:end])
                    del buffer[:end + 1]
                    if len(line) > MAX_COMMAND_BYTES:
                        reply(output_fd, {"ok": False, "error": "command exceeds 1024 bytes"})
                        return
                    try:
                        command = json.loads(line)
                        if not isinstance(command, dict):
                            raise ValueError("expected a command object")
                        release = command == {"op": "release"}
                        axis = command.pop("axis", "both")
                        if axis not in ("pan", "tilt", "both"):
                            raise ValueError("axis must be pan, tilt or both")
                        position = (None, None) if release else limits.position(command)
                    except (UnicodeError, ValueError) as exc:
                        reply(output_fd, {"ok": False, "error": str(exc)})
                        continue
                    if release:
                        driver.release()
                        deadline = None
                    else:
                        driver.set_position(*position, axis=axis)
                        deadline = time.monotonic() + idle_s
                    reply(output_fd, {"ok": True, "pan_deg": position[0], "tilt_deg": position[1]})
                if len(buffer) > MAX_COMMAND_BYTES:
                    reply(output_fd, {"ok": False, "error": "command exceeds 1024 bytes"})
                    return
    finally:
        driver.release()


def interrupted(signum, _frame):
    raise InterruptedError(f"received signal {signum}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    backend = parser.add_mutually_exclusive_group()
    backend.add_argument("--simulate", action="store_true", help="Use simulated output (default)")
    backend.add_argument("--hardware", action="store_true", help="Use the Pi's PCA9685 on I²C bus 1")
    parser.add_argument("--limits", type=Path, help="Measured pan_min_deg, pan_max_deg, tilt_min_deg and tilt_max_deg JSON")
    parser.add_argument("--idle-ms", type=int, default=2500, help="Disable PWM after this many idle ms (default: 2500)")
    args = parser.parse_args()
    if args.hardware and args.limits is None:
        parser.error("--hardware requires --limits with measured limits for both axes")
    if not 100 <= args.idle_ms <= 10_000:
        parser.error("--idle-ms must be between 100 and 10000")
    try:
        limits = Limits.from_file(args.limits, require_all=args.hardware) if args.limits else Limits()
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    signal.signal(signal.SIGHUP, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    driver = Pca9685Output(I2cTransport()) if args.hardware else SimulatedOutput()
    try:
        with hardware_lock() if args.hardware else nullcontext():
            serve(sys.stdin.fileno(), sys.stdout.fileno(), driver, limits, args.idle_ms / 1000)
    except (KeyboardInterrupt, OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"Pan-tilt driver stopped: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
