#!/usr/bin/env python3
"""Collect time-aligned boat transitions on the laptop, using JSON Lines.

Pass --boat-url http://ESP32_IP to read GET /v1/status. Set BOAT_API_KEY
in the process environment. For offline replay, embed the exact GET response
as "status" and its laptop receipt time as "status_t_ms" in each observation.
With --boat-url, wait for the collector's JSON reply on stdout after each
observe event. Send movement only after the preceding observation is recorded.
In a single Python process, call StatusClient.read() and writer.observe()
synchronously before the existing controller sends its command.

The laptop controller writes these events, in order, to stdin or --events:

    {"event":"observe","session_id":"<arm session ID>","t_ms":1000,
     "vision":{"boat_x_m":0,"boat_y_m":0,"boat_yaw_deg":0,
               "target_x_m":1,"target_y_m":0.2}}
    {"event":"applied","session_id":"<same session ID>","sent_ms":1040,
     "ack_ms":1050,"result":{"seq":1,"output":{"steering":0.2,"throttle_pct":75}}}
    {"event":"observe","session_id":"<same session ID>","t_ms":1100,
     "vision":{"boat_x_m":0.03,"boat_y_m":0,"boat_yaw_deg":2,
               "target_x_m":1,"target_y_m":0.2}}

Encode each event on one line. Use the laptop's monotonic_ms() for all
event times. Observation t_ms is the source frame time. Pose and target
share a metric plane, yaw is measured CCW from +X. Use vision=null when
either track is invalid. Emit {"event":"end"} when stopping or resetting.
An observation can set "done":true if it marks a valid terminal state.

The applied result is the actual successful POST /v1/control response.
Observe before sending the command. Record the acknowledgement, then use a
frame captured after it. The next status must confirm the same seq/output.
CSV contains state_*, action_*, and next_* numeric columns. IMU validity
masks distinguish missing or stale samples from a measured zero. For a model
predicting transitions, combine state_* with action_steering and action_throttle,
then use next_* as targets. Throttle is normalized to 0–1 in the CSV.
"""

import argparse
import csv
import json
import math
import os
import re
import sys
import time
from collections import Counter
from contextlib import nullcontext
from dataclasses import dataclass
from http.client import HTTPException
from pathlib import Path
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener


AXES = ("x", "y", "z")
IMU_GROUPS = (
    ("accel_mps2", "accel", "mps2", "valid_accel_gyro", "sample_age_ms"),
    ("gyro_dps", "gyro", "dps", "valid_accel_gyro", "sample_age_ms"),
    ("mag_ut", "mag", "ut", "valid_mag", "mag_sample_age_ms"),
)
POSE_COLUMNS = (
    "boat_x_m", "boat_y_m", "yaw_sin", "yaw_cos", "target_x_m", "target_y_m",
    "target_forward_m", "target_left_m", "target_distance_m",
)
FEATURE_COLUMNS = (
    *POSE_COLUMNS, "steering", "throttle", "valid_accel_gyro", "valid_mag",
    *(f"{sensor}_{axis}_{unit}" for _, sensor, unit, _, _ in IMU_GROUPS for axis in AXES),
)
CSV_COLUMNS = (
    "episode_id", "state_t_ms", "state_status_t_ms", "action_sent_ms", "action_ack_ms",
    "next_t_ms", "next_status_t_ms",
    "dt_s", "done", "action_seq", "action_steering", "action_throttle",
    *(f"{prefix}_{column}" for prefix in ("state", "next") for column in FEATURE_COLUMNS),
)


def monotonic_ms():
    return time.monotonic_ns() // 1_000_000


def number(value, name):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def nonnegative_int(value, name):
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer")
    return value


def session_id(event):
    value = event["session_id"]
    if not isinstance(value, str) or re.fullmatch(r"[0-9a-f]{32}", value) is None:
        raise ValueError("session_id must be 32 lowercase hex characters")
    return value


def parse_seq(value):
    seq = nonnegative_int(value, "seq")
    if not 1 <= seq <= 4294967295:
        raise ValueError("seq is outside the API range")
    return seq


def parse_output(value):
    steering = number(value["steering"], "steering")
    throttle = nonnegative_int(value["throttle_pct"], "throttle_pct")
    if not -1 <= steering <= 1 or throttle > 100:
        raise ValueError("output is outside the API range")
    return steering, throttle


def imu_features(imu, cutoff_ms):
    if imu is not None and not isinstance(imu, dict):
        raise ValueError("imu must be an object or null")
    fields = {}
    for source, sensor, unit, valid_column, age_key in IMU_GROUPS:
        axes = imu.get(source) if imu is not None else None
        valid = axes is not None and nonnegative_int(imu[age_key], age_key) <= cutoff_ms
        fields[valid_column] = fields.get(valid_column, 1) and int(valid)
        for axis in AXES:
            fields[f"{sensor}_{axis}_{unit}"] = number(axes[axis], source) if valid else 0.0
    return fields


def state_features(vision, output, imu, cutoff_ms):
    boat_x = number(vision["boat_x_m"], "boat_x_m")
    boat_y = number(vision["boat_y_m"], "boat_y_m")
    yaw = math.radians(number(vision["boat_yaw_deg"], "boat_yaw_deg"))
    target_x = number(vision["target_x_m"], "target_x_m")
    target_y = number(vision["target_y_m"], "target_y_m")
    sin_yaw, cos_yaw = math.sin(yaw), math.cos(yaw)
    delta_x, delta_y = target_x - boat_x, target_y - boat_y
    return {
        "boat_x_m": boat_x,
        "boat_y_m": boat_y,
        "yaw_sin": sin_yaw,
        "yaw_cos": cos_yaw,
        "target_x_m": target_x,
        "target_y_m": target_y,
        "target_forward_m": delta_x * cos_yaw + delta_y * sin_yaw,
        "target_left_m": -delta_x * sin_yaw + delta_y * cos_yaw,
        "target_distance_m": math.hypot(delta_x, delta_y),
        "steering": output[0],
        "throttle": output[1] / 100,
        **imu_features(imu, cutoff_ms),
    }


@dataclass(frozen=True)
class Observation:
    session: str
    t_ms: int
    status_t_ms: int
    uptime_ms: int
    seq: int | None
    output: tuple[float, int]
    features: dict


@dataclass(frozen=True)
class Action:
    sent_ms: int
    ack_ms: int
    seq: int
    output: tuple[float, int]


class TransitionWriter:
    def __init__(self, csv_file, max_skew_ms=200, max_step_ms=500, max_imu_age_ms=200):
        self.csv_file = csv_file
        self.writer = csv.DictWriter(csv_file, fieldnames=CSV_COLUMNS)
        self.writer.writeheader()
        self.max_skew_ms = max_skew_ms
        self.max_step_ms = max_step_ms
        self.max_imu_age_ms = max_imu_age_ms
        self.rows = 0
        self.skipped = Counter()
        self.reset()

    def reset(self):
        self.previous = None
        self.pending = None

    def observe(self, event, status, status_t_ms):
        session = session_id(event)
        t_ms = nonnegative_int(event["t_ms"], "t_ms")
        status_t_ms = nonnegative_int(status_t_ms, "status_t_ms")
        done = event.get("done", False)
        if type(done) is not bool:
            raise ValueError("done must be a boolean")
        if event["vision"] is None or status["state"] != "armed":
            self.skipped["invalid_observation"] += 1
            self.reset()
            return False
        if not 0 <= status_t_ms - t_ms <= self.max_skew_ms:
            self.skipped["status_frame_skew"] += 1
            self.reset()
            return False

        output = parse_output(status["output"])
        after = Observation(
            session, t_ms, status_t_ms, nonnegative_int(status["uptime_ms"], "uptime_ms"),
            None if status["last_seq"] is None else parse_seq(status["last_seq"]),
            output, state_features(event["vision"], output, status["imu"], self.max_imu_age_ms),
        )
        pending, self.pending = self.pending, None
        self.previous = None if done else after
        if pending is None:
            return not done

        before, action = pending
        elapsed_ms = after.t_ms - before.t_ms
        if not (
            after.session == before.session
            and action.ack_ms <= after.t_ms
            and 0 < elapsed_ms <= self.max_step_ms
            and after.uptime_ms >= before.uptime_ms
            and after.seq == action.seq
            and after.output == action.output
        ):
            self.skipped["unmatched_transition"] += 1
            return not done

        row = {
            "episode_id": before.session,
            "state_t_ms": before.t_ms,
            "state_status_t_ms": before.status_t_ms,
            "action_sent_ms": action.sent_ms,
            "action_ack_ms": action.ack_ms,
            "next_t_ms": after.t_ms,
            "next_status_t_ms": after.status_t_ms,
            "dt_s": elapsed_ms / 1000,
            "done": int(done),
            "action_seq": action.seq,
            "action_steering": action.output[0],
            "action_throttle": action.output[1] / 100,
            **{f"state_{key}": value for key, value in before.features.items()},
            **{f"next_{key}": value for key, value in after.features.items()},
        }
        self.writer.writerow(row)
        self.csv_file.flush()
        self.rows += 1
        return not done

    def applied(self, event):
        session = session_id(event)
        result = event["result"]
        action = Action(
            nonnegative_int(event["sent_ms"], "sent_ms"),
            nonnegative_int(event["ack_ms"], "ack_ms"),
            parse_seq(result["seq"]),
            parse_output(result["output"]),
        )
        before = self.previous
        self.reset()
        if (
            before is None
            or session != before.session
            or not before.status_t_ms <= action.sent_ms <= action.ack_ms
            or action.ack_ms - before.t_ms > self.max_step_ms
            or (before.seq is not None and action.seq <= before.seq)
        ):
            self.skipped["unmatched_action"] += 1
            return
        self.pending = before, action


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class StatusClient:
    def __init__(self, base_url, key, timeout):
        parsed = urlsplit(base_url)
        if (
            parsed.scheme not in ("http", "https") or not parsed.hostname
            or parsed.username is not None or parsed.password is not None
            or parsed.path not in ("", "/") or parsed.query or parsed.fragment
        ):
            raise ValueError("--boat-url must be an HTTP(S) origin, such as http://ESP32_IP")
        self.url = base_url.rstrip("/") + "/v1/status"
        self.headers = {"Authorization": f"Bearer {key}", "Accept": "application/json"}
        self.timeout = timeout
        self.opener = build_opener(ProxyHandler({}), NoRedirect())

    def read(self):
        request = Request(self.url, headers=self.headers, method="GET")
        with self.opener.open(request, timeout=self.timeout) as response:
            data = response.read(65537)
        received_ms = monotonic_ms()
        if len(data) > 65536:
            raise ValueError("status response exceeds 64 KiB")
        return json.loads(data), received_ms


def collect(events, writer, client=None):
    for line_number, line in enumerate(events, 1):
        if not line.strip():
            continue
        kind = None
        try:
            event = json.loads(line)
            kind = event["event"]
            if kind == "observe":
                if "status" in event:
                    status, received_ms = event["status"], event["status_t_ms"]
                elif client is not None:
                    status, received_ms = client.read()
                else:
                    raise ValueError("observe needs status/status_t_ms or --boat-url")
                ready = writer.observe(event, status, received_ms)
                if client is not None:
                    print(json.dumps({"event": "observed", "ready": ready}), flush=True)
            elif kind == "applied":
                writer.applied(event)
            elif kind == "end":
                writer.reset()
            else:
                raise ValueError("unknown event type")
        except (ValueError, TypeError, KeyError, OverflowError, URLError, TimeoutError, HTTPException) as exc:
            writer.reset()
            writer.skipped["input_error"] += 1
            print(f"Line {line_number}: {exc}", file=sys.stderr)
            if client is not None and kind == "observe":
                print('{"event":"observed","ready":false}', flush=True)


def main():
    parser = argparse.ArgumentParser(
        description="Write state/action/next-state CSV from laptop observations and ESP32 acknowledgements.",
    )
    parser.add_argument("--events", type=Path, help="JSONL input file (default: stdin)")
    parser.add_argument("--output", type=Path, required=True, help="New CSV file")
    parser.add_argument("--boat-url", help="HTTP(S) origin for live GET /v1/status; set BOAT_API_KEY")
    parser.add_argument("--timeout", type=float, default=0.3, help="HTTP timeout in seconds")
    parser.add_argument("--max-skew-ms", type=int, default=200, help="Maximum frame/status gap")
    parser.add_argument("--max-step-ms", type=int, default=500, help="Maximum transition length")
    parser.add_argument("--max-imu-age-ms", type=int, default=200, help="Maximum age of an IMU sample")
    args = parser.parse_args()
    if (
        not math.isfinite(args.timeout) or args.timeout <= 0
        or min(args.max_skew_ms, args.max_step_ms, args.max_imu_age_ms) <= 0
    ):
        parser.error("timing limits must be positive")
    client = None
    if args.boat_url:
        key = os.environ.get("BOAT_API_KEY")
        if not key:
            parser.error("--boat-url requires BOAT_API_KEY")
        try:
            client = StatusClient(args.boat_url, key, args.timeout)
        except ValueError as exc:
            parser.error(str(exc))

    events = args.events.open(encoding="utf-8") if args.events else nullcontext(sys.stdin)
    with events as source, args.output.open("x", newline="", encoding="utf-8") as destination:
        writer = TransitionWriter(destination, args.max_skew_ms, args.max_step_ms, args.max_imu_age_ms)
        try:
            collect(source, writer, client)
        except KeyboardInterrupt:
            pass
        print(f"Saved {writer.rows} rows to {args.output}. Skipped {dict(writer.skipped)}.", file=sys.stderr)
    return 0 if writer.rows else 1


if __name__ == "__main__":
    raise SystemExit(main())
