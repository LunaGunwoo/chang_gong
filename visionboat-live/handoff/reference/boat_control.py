"""Synchronous laptop-side control for the boat API and training CSV.

An operator explicitly calls arm(). While armed, pass the latest vision
observation and its laptop monotonic capture timestamp to step() about every
100 ms. Pause or stop an episode with stop() before leaving the control loop.
"""

import json
import math
from dataclasses import dataclass
from http.client import HTTPException
from urllib.error import HTTPError
from urllib.parse import urljoin
from urllib.request import Request

from collect_boat_csv import (
    StatusClient,
    monotonic_ms,
    nonnegative_int,
    number,
    parse_output,
    parse_seq,
    session_id,
)


_API_ERRORS = (OSError, HTTPException, ValueError, TypeError, KeyError, OverflowError)


class BoatClient(StatusClient):
    def __init__(self, base_url, key, timeout=0.2):
        if not isinstance(key, str) or not key.strip():
            raise ValueError("boat API key is required")
        if number(timeout, "timeout") <= 0:
            raise ValueError("timeout must be positive")
        super().__init__(base_url, key, timeout)

    def _post(self, path, expected_status, payload=None):
        headers = self.headers.copy()
        data = b""
        if payload is not None:
            headers["Content-Type"] = "application/json"
            data = json.dumps(payload, allow_nan=False).encode("utf-8")
        request = Request(urljoin(self.url, path), data=data, headers=headers, method="POST")
        with self.opener.open(request, timeout=self.timeout) as response:
            if response.status != expected_status:
                raise ValueError(f"{path} returned HTTP {response.status}, expected {expected_status}")
            if expected_status == 204:
                return None
            data = response.read(65537)
        if len(data) > 65536:
            raise ValueError(f"{path} response exceeds 64 KiB")
        result = json.loads(data)
        if not isinstance(result, dict):
            raise ValueError(f"{path} response must be a JSON object")
        return result

    def arm(self):
        return self._post("/v1/arm", 200)

    def control(self, command):
        return self._post("/v1/control", 200, command)

    def stop(self):
        self._post("/v1/stop", 204)


@dataclass(frozen=True)
class StepResult:
    state: str
    command: dict | None = None
    reason: str | None = None
    stop_confirmed: bool | None = None


def _limits(status):
    limits = status["limits"]
    minimum = nonnegative_int(limits["min_throttle_pct"], "min_throttle_pct")
    maximum = nonnegative_int(limits["max_throttle_pct"], "max_throttle_pct")
    watchdog = nonnegative_int(limits["watchdog_ms"], "watchdog_ms")
    if not 1 <= minimum <= maximum <= 100 or not watchdog:
        raise ValueError("invalid ESP32 throttle limits or watchdog")
    return minimum, maximum, watchdog


class BoatController:
    def __init__(
        self, client, writer, *, kp=0.02, stop_distance_m=0.20, slow_distance_m=0.80,
        turn_threshold_deg=30.0, max_frame_age_ms=200,
    ):
        self.kp = number(kp, "kp")
        self.stop_distance_m = number(stop_distance_m, "stop_distance_m")
        self.slow_distance_m = number(slow_distance_m, "slow_distance_m")
        self.turn_threshold_deg = number(turn_threshold_deg, "turn_threshold_deg")
        self.max_frame_age_ms = nonnegative_int(max_frame_age_ms, "max_frame_age_ms")
        if not (
            self.kp > 0 and 0 < self.stop_distance_m < self.slow_distance_m
            and 0 < self.turn_threshold_deg <= 180 and self.max_frame_age_ms > 0
        ):
            raise ValueError("invalid controller gain, approach distances, turn threshold or frame age")
        self.client = client
        self.writer = writer
        self.session_id = None
        self.state = "stopped"
        self._last_result = StepResult("stopped", reason="not armed")

    def arm(self):
        """Start one episode after explicit operator approval. Return its session ID."""
        if self.session_id is not None:
            raise RuntimeError("boat controller is already armed")
        self.writer.reset()
        status, _ = self.client.read()
        if status["state"] != "stopped" or parse_output(status["output"]) != (0.0, 0):
            raise RuntimeError("ESP32 must report stopped with neutral output before arming")
        _, _, watchdog = _limits(status)

        sent_ms = monotonic_ms()
        try:
            result = self.client.arm()
            session = session_id(result)
            if nonnegative_int(result["watchdog_ms"], "watchdog_ms") != watchdog:
                raise ValueError("ESP32 returned an unexpected arm watchdog")
            if monotonic_ms() - sent_ms >= watchdog:
                raise TimeoutError("arm acknowledgement exceeded the watchdog window")
        except HTTPError as exc:
            if exc.code in (401, 409):
                raise RuntimeError(f"ESP32 rejected arm with HTTP {exc.code}") from exc
            self._raise_arm_error(exc)
        except _API_ERRORS as exc:
            self._raise_arm_error(exc)

        self.session_id = session
        self.state = "armed"
        self._watchdog_ms = watchdog
        self._last_sent_ms = sent_ms
        self._last_capture_ms = None
        self._last_seq = None
        self._last_output = (0.0, 0)
        return session

    def _raise_arm_error(self, exc):
        result = self._finish("stopped", f"arm failed: {exc}")
        raise RuntimeError(result.reason) from exc

    def _finish(self, state, reason):
        self.session_id = None
        self.state = state
        self.writer.reset()
        try:
            self.client.stop()
        except _API_ERRORS as exc:
            self._last_result = StepResult(
                state, reason=f"{reason}. Stop acknowledgement unavailable: {exc}", stop_confirmed=False,
            )
        else:
            self._last_result = StepResult(state, reason=reason, stop_confirmed=True)
        return self._last_result

    def stop(self):
        """Disarm locally and request the ESP32 to clear its session and outputs."""
        return self._finish("stopped", "operator stop")

    def _validate_timing(self, capture_ms, now_ms):
        if not 0 <= now_ms - capture_ms <= self.max_frame_age_ms:
            raise ValueError("vision observation is stale or future-dated")
        if now_ms - self._last_sent_ms >= self._watchdog_ms:
            raise TimeoutError("ESP32 watchdog window elapsed")

    def step(self, vision, capture_ms):
        """Send at most one command from the latest pose and log confirmed transitions."""
        if self.session_id is None:
            return self._last_result
        if vision is None:
            return self._finish("stopped", "vision unavailable")

        try:
            return self._step_armed(vision, capture_ms)
        except _API_ERRORS as exc:
            return self._finish("stopped", str(exc))

    def _step_armed(self, vision, capture_ms):
        capture_ms = nonnegative_int(capture_ms, "capture_ms")
        self._validate_timing(capture_ms, monotonic_ms())
        if self._last_capture_ms is not None and capture_ms <= self._last_capture_ms:
            raise ValueError("vision capture time must increase")

        boat_x = number(vision["boat_x_m"], "boat_x_m")
        boat_y = number(vision["boat_y_m"], "boat_y_m")
        yaw = number(vision["boat_yaw_deg"], "boat_yaw_deg") % 360
        dx = number(vision["target_x_m"], "target_x_m") - boat_x
        dy = number(vision["target_y_m"], "target_y_m") - boat_y
        distance = number(math.hypot(dx, dy), "distance")
        status, status_ms = self.client.read()
        self._validate_timing(capture_ms, status_ms)
        if status["state"] != "armed":
            raise ValueError(f"ESP32 state is {status['state']}: {status.get('stop_reason')}")
        minimum, maximum, watchdog = _limits(status)
        if self._watchdog_ms != watchdog:
            raise ValueError("ESP32 watchdog changed during the session")
        last_seq = None if status["last_seq"] is None else parse_seq(status["last_seq"])
        if last_seq != self._last_seq or parse_output(status["output"]) != self._last_output:
            raise ValueError("ESP32 status does not confirm the last applied output")

        arrived = distance <= self.stop_distance_m
        observation = {"session_id": self.session_id, "t_ms": capture_ms, "vision": vision, "done": arrived}
        ready = self.writer.observe(observation, status, status_ms)
        if arrived:
            return self._finish("arrived", "target within stop distance")
        if not ready:
            raise ValueError("observation cannot be aligned to ESP32 status")

        heading = math.degrees(math.atan2(dy, dx))
        error = (heading - yaw + 180) % 360 - 180
        if abs(error) > self.turn_threshold_deg:
            throttle = minimum
        else:
            approach_span = self.slow_distance_m - self.stop_distance_m
            fraction = min(1.0, (distance - self.stop_distance_m) / approach_span)
            throttle = round(minimum + fraction * (maximum - minimum))
        command = {
            "session_id": self.session_id,
            "seq": parse_seq((self._last_seq or 0) + 1),
            "steering": max(-1.0, min(1.0, self.kp * error)),
            "throttle_pct": throttle,
        }
        sent_ms = monotonic_ms()
        self._validate_timing(capture_ms, sent_ms)
        result = self.client.control(command)
        ack_ms = monotonic_ms()
        if ack_ms - sent_ms >= self._watchdog_ms:
            raise TimeoutError("control acknowledgement exceeded the watchdog window")
        output = parse_output(result["output"])
        if (
            parse_seq(result["seq"]) != command["seq"] or output[1] != throttle
            or not math.isclose(output[0], command["steering"], rel_tol=0, abs_tol=1e-6)
        ):
            raise ValueError("ESP32 acknowledgement does not match the command")
        self.writer.applied({
            "session_id": self.session_id, "sent_ms": sent_ms, "ack_ms": ack_ms, "result": result,
        })
        self._last_capture_ms = capture_ms
        self._last_sent_ms = sent_ms
        self._last_seq = command["seq"]
        self._last_output = output
        self.state = "driving"
        return StepResult("driving", command=command)
