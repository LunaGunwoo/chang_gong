#!/usr/bin/env python3
"""Loopback MJPEG + JSON status server for live laptop USB camera, Chess YOLO, and AprilTag 25h9."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import sys
import threading
import time
from dataclasses import dataclass, replace
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import ProxyHandler, Request, build_opener

import cv2
import numpy as np

VISION_DIR = Path(__file__).resolve().parent
ROOT_DIR = VISION_DIR.parent
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

from boat_vision import (  # noqa: E402
    BoatVision,
    Calibration,
    battery_contact,
    default_cardinal_calibration,
    scale_calibration,
)
from detect_pink import PinkDetector, draw_box  # noqa: E402
from detect_yolo import YoloDetector  # noqa: E402
from laptop_demo import ROLE_LABELS, annotate_tags, build_detector  # noqa: E402
from pose_graph import (  # noqa: E402
    FrozenStaticMap,
    ScanFrame,
    StaticMapBuilder,
    check_frozen_map_distance_consistency,
    expand_frozen_map_with_covisible_tag,
    load_frozen_map,
    measure_covisible_pairs,
    save_frozen_map,
)
from session_recorder import VisionSessionRecorder  # noqa: E402
from world_map import GlobalWorldMap  # noqa: E402


@dataclass(frozen=True)
class ModelSpec:
    key: str
    label: str
    path: Path | None
    loader: str
    prompts: tuple[str, ...] | None
    class_filter: tuple[str, ...] | None
    imgsz: int


MODEL_CATALOG: tuple[ModelSpec, ...] = (
    ModelSpec(
        "rescue-yolo",
        "요구조자 YOLO26n (NCNN·실시간)",
        VISION_DIR / "models" / "rescue_ncnn_model",
        "rescue-ncnn",
        None,
        None,
        512,
    ),
    ModelSpec(
        "pink-rule",
        "요구조자 룰베이스 (핑크·실시간)",
        None,
        "pink",
        None,
        None,
        540,
    ),
    ModelSpec(
        "yoloe-pawn",
        "YOLOE 흰색 폰 (체스판 불필요·세그)",
        VISION_DIR / "models" / "yoloe-11s-seg.pt",
        "yoloe",
        ("white chess pawn",),
        None,
        480,
    ),
    ModelSpec(
        "world-pawn",
        "YOLO-World 흰색 폰 (체스판 불필요)",
        VISION_DIR / "models" / "yolov8s-worldv2.pt",
        "world",
        ("white chess pawn",),
        None,
        480,
    ),
    ModelSpec(
        "white-pawn-v8m",
        "Chess YOLOv8m (체스판 기반)",
        VISION_DIR / "models" / "chess_yolov8m.pt",
        "yolo",
        None,
        ("white_pawn",),
        480,
    ),
    ModelSpec("none", "AprilTag 25h9만", None, "none", None, None, 480),
)


def _spec_available(spec: ModelSpec) -> bool:
    if spec.path is None:
        return True
    if spec.loader == "rescue-ncnn":
        return (
            spec.path.is_dir()
            and (spec.path / "config.json").is_file()
            and (spec.path / "model.ncnn.param").is_file()
            and (spec.path / "model.ncnn.bin").is_file()
        )
    return spec.path.is_file()


def available_models() -> list[dict[str, str]]:
    return [{"key": spec.key, "label": spec.label} for spec in MODEL_CATALOG if _spec_available(spec)]


def _catalog_entry(key: str) -> ModelSpec:
    for spec in MODEL_CATALOG:
        if spec.key == key:
            if not _spec_available(spec):
                raise ValueError(f"model checkpoint missing: {spec.path}")
            return spec
    raise ValueError(f"unknown model key: {key!r}")


def _draw_hud(vis: np.ndarray, lines: list[str]) -> None:
    y = 26
    for line in lines:
        cv2.putText(vis, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(vis, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (60, 240, 130), 2, cv2.LINE_AA)
        y += 26


def _rotate_frame(frame: np.ndarray, rotate_deg: int) -> np.ndarray:
    if rotate_deg == 90:
        return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    if rotate_deg == 180:
        return cv2.rotate(frame, cv2.ROTATE_180)
    if rotate_deg == 270:
        return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    return frame


def _unrotate_point(pt: tuple[float, float], raw_wh: tuple[int, int], rotate_deg: int) -> tuple[float, float]:
    raw_w, raw_h = int(raw_wh[0]), int(raw_wh[1])
    x, y = float(pt[0]), float(pt[1])
    if rotate_deg == 90:
        return float(y), float((raw_h - 1) - x)
    if rotate_deg == 180:
        return float((raw_w - 1) - x), float((raw_h - 1) - y)
    if rotate_deg == 270:
        return float((raw_w - 1) - y), float(x)
    return x, y


def _safe_read_frame(cap) -> tuple[bool, np.ndarray | None, str | None]:
    try:
        ok, frame = cap.read()
    except cv2.error as exc:
        return False, None, f"MJPG 디코드 오류: {exc.err if hasattr(exc, 'err') else exc}"
    if not ok or frame is None or getattr(frame, "size", 0) == 0:
        return False, None, None
    return True, frame, None


def _fourcc_str(cap: cv2.VideoCapture) -> str:
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    return "".join(chr((code >> (8 * i)) & 0xFF) for i in range(4))


def discover_cameras() -> list[dict[str, object]]:
    """Discover primary capture V4L2 camera nodes from sysfs without duplicate metadata nodes."""
    v4l_root = Path("/sys/class/video4linux")
    if not v4l_root.is_dir():
        return []

    nodes: list[tuple[int, Path]] = []
    for entry in v4l_root.iterdir():
        if entry.name.startswith("video") and entry.name[5:].isdigit():
            nodes.append((int(entry.name[5:]), entry))
    nodes.sort(key=lambda item: item[0])

    cameras: list[dict[str, object]] = []
    seen_devices: set[str] = set()
    for idx, entry in nodes:
        dev_link = entry / "device"
        dev_key = str(dev_link.resolve()) if dev_link.exists() else f"idx:{idx}"
        if dev_key in seen_devices:
            continue
        seen_devices.add(dev_key)
        name_file = entry / "name"
        name = name_file.read_text(encoding="utf-8", errors="ignore").strip() if name_file.is_file() else f"Camera #{idx}"
        is_usb = "integrated" not in name.casefold()
        cameras.append(
            {
                "id": idx,
                "kind": "usb" if is_usb else "integrated",
                "label": f"USB 카메라 (#{idx})" if is_usb else f"내장 카메라 (#{idx})",
                "name": name,
            }
        )
    return cameras


def find_usb_camera_index(preferred: int | None = None) -> int:
    cams = discover_cameras()
    usb_ids = [int(cam["id"]) for cam in cams if cam["kind"] == "usb"]
    if preferred is not None and preferred in usb_ids:
        return preferred
    if usb_ids:
        return usb_ids[0]
    if cams:
        return int(cams[0]["id"])
    return 0


class _VisionPublisher:
    """Background non-blocking publisher from camera stream to bridge POST /api/vision."""

    def __init__(self, api_url: str | None = None):
        self._explicit_url = api_url.rstrip("/") if api_url else None
        self._opener = build_opener(ProxyHandler({}))
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._stop = threading.Event()
        self._latest: tuple[float, dict | None, dict | None] | None = None
        self._active_url: str | None = None
        self._last_error: str | None = None
        self._sent_count = 0
        self._thread = threading.Thread(target=self._run, name="vision-bridge-pub", daemon=True)
        self._thread.start()

    def _candidate_urls(self) -> list[str]:
        if self._explicit_url:
            base = self._explicit_url[:-11] if self._explicit_url.endswith("/api/vision") else self._explicit_url
            return [base + "/api/vision"]
        ports: list[str] = []
        env_port = os.environ.get("VISIONBOAT_API_PORT")
        if env_port:
            ports.append(env_port)
        ports.extend(["8796", "8794", "8793", "8780"])
        seen: set[str] = set()
        urls: list[str] = []
        for port in ports:
            if port not in seen:
                seen.add(port)
                urls.append(f"http://127.0.0.1:{port}/api/vision")
        return urls

    def publish(self, captured_s: float, boat: dict | None, target: dict | None) -> None:
        with self._lock:
            self._latest = (captured_s, boat, target)
            self._event.set()

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            return {
                "connected": self._active_url is not None and self._last_error is None,
                "url": self._active_url,
                "sent": self._sent_count,
                "error": self._last_error,
            }

    def stop(self) -> None:
        self._stop.set()
        self._event.set()
        self._thread.join(timeout=1.5)

    def _post(self, url: str, payload: dict) -> bool:
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        req = Request(
            url,
            method="POST",
            data=body,
            headers={"Content-Type": "application/json", "Cache-Control": "no-store"},
        )
        with self._opener.open(req, timeout=0.35) as resp:
            return resp.status in (200, 204)

    def _run(self) -> None:
        while not self._stop.is_set():
            self._event.wait(timeout=0.5)
            self._event.clear()
            with self._lock:
                sample = self._latest
                self._latest = None
            if sample is None:
                continue
            captured_s, boat, target = sample
            age_ms = round(max(0.0, (time.monotonic() - captured_s) * 1000.0), 2)
            payload = {"boat": boat, "target": target, "capture_age_ms": age_ms}
            urls = ([self._active_url] if self._active_url else []) + [
                u for u in self._candidate_urls() if u != self._active_url
            ]
            delivered = False
            last_err = None
            for url in urls:
                try:
                    if self._post(url, payload):
                        with self._lock:
                            self._active_url = url
                            self._last_error = None
                            self._sent_count += 1
                        delivered = True
                        break
                except (URLError, OSError, ValueError) as exc:
                    last_err = str(exc)
            if not delivered:
                with self._lock:
                    self._active_url = None
                    self._last_error = last_err


DEFAULT_SWAP_AXES: bool = False
DEFAULT_PAN_SIGN: float = 1.0
DEFAULT_TILT_SIGN: float = 1.0
BASE_PX_PER_DEG_X: float = 8.25  # measured at 640px width
BASE_PX_PER_DEG_Y: float = 7.54  # measured at 480px height
SPEED_PRESETS: dict[str, dict[str, float]] = {
    "slow": {"kp_vel": 1.1, "max_vel": 12.0, "max_accel": 30.0},
    "normal": {"kp_vel": 1.9, "max_vel": 26.0, "max_accel": 65.0},
    "fast": {"kp_vel": 2.8, "max_vel": 42.0, "max_accel": 110.0},
}


def compute_smooth_gimbal_step(
    *,
    target_px: tuple[float, float] | None,
    frame_size: tuple[int, int],
    current_pan_deg: float,
    current_tilt_deg: float,
    vel_pan_dps: float,
    vel_tilt_dps: float,
    dt_s: float,
    limits: dict[str, float],
    invert_pan: bool = False,
    invert_tilt: bool = False,
    swap_axes: bool = DEFAULT_SWAP_AXES,
    speed: str = "normal",
    deadband_deg: float = 2.0,
) -> tuple[float, float, float, float, tuple[float, float] | None, tuple[float, float] | None]:
    """Advance smooth velocity/acceleration-limited gimbal pose toward target_px."""
    dt = max(0.01, min(0.15, float(dt_s)))
    preset = SPEED_PRESETS.get(speed, SPEED_PRESETS["normal"])
    kp_vel = preset["kp_vel"]
    max_vel = preset["max_vel"]
    max_accel = preset["max_accel"]

    def _clamp(val: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, val))

    width = max(2.0, float(frame_size[0]))
    height = max(2.0, float(frame_size[1]))

    if target_px is not None:
        cx, cy = width * 0.5, height * 0.5
        dx = float(target_px[0]) - cx
        dy = float(target_px[1]) - cy
        ex = _clamp(dx / cx, -1.0, 1.0)
        ey = _clamp(dy / cy, -1.0, 1.0)
        err_px: tuple[float, float] | None = (round(dx, 1), round(dy, 1))
        err_norm: tuple[float, float] | None = (round(ex, 3), round(ey, 3))

        px_per_deg_x = BASE_PX_PER_DEG_X * (width / 640.0)
        px_per_deg_y = BASE_PX_PER_DEG_Y * (height / 480.0)
        deg_x = dx / max(1.0, px_per_deg_x)
        deg_y = dy / max(1.0, px_per_deg_y)

        deg_pan_raw, deg_tilt_raw = (deg_y, deg_x) if swap_axes else (deg_x, deg_y)
        pan_sign = -DEFAULT_PAN_SIGN if invert_pan else DEFAULT_PAN_SIGN
        tilt_sign = -DEFAULT_TILT_SIGN if invert_tilt else DEFAULT_TILT_SIGN

        def _desired_vel(err_deg: float) -> float:
            mag = abs(err_deg)
            if mag <= deadband_deg:
                return 0.0
            excess = mag - deadband_deg
            ease = 0.45 + 0.55 * min(1.0, excess / 3.0)
            return math.copysign(min(max_vel, excess * kp_vel * ease), err_deg)

        des_vp = _desired_vel(pan_sign * deg_pan_raw)
        des_vt = _desired_vel(tilt_sign * deg_tilt_raw)
    else:
        err_px = None
        err_norm = None
        des_vp = 0.0
        des_vt = 0.0

    dv_max = max_accel * dt
    next_vp = float(vel_pan_dps) + _clamp(des_vp - float(vel_pan_dps), -dv_max, dv_max)
    next_vt = float(vel_tilt_dps) + _clamp(des_vt - float(vel_tilt_dps), -dv_max, dv_max)
    if des_vp == 0.0 and abs(next_vp) < 0.05:
        next_vp = 0.0
    if des_vt == 0.0 and abs(next_vt) < 0.05:
        next_vt = 0.0

    pan_min = float(limits.get("pan_min_deg", 65.0))
    pan_max = float(limits.get("pan_max_deg", 135.0))
    tilt_min = float(limits.get("tilt_min_deg", 0.0))
    tilt_max = float(limits.get("tilt_max_deg", 180.0))

    raw_pan = float(current_pan_deg) + next_vp * dt
    raw_tilt = float(current_tilt_deg) + next_vt * dt
    next_pan = _clamp(raw_pan, pan_min, pan_max)
    next_tilt = _clamp(raw_tilt, tilt_min, tilt_max)
    if next_pan != raw_pan:
        next_vp = 0.0
    if next_tilt != raw_tilt:
        next_vt = 0.0

    return next_pan, next_tilt, next_vp, next_vt, err_px, err_norm


def compute_pantilt_step(
    *,
    target_px: tuple[float, float],
    frame_size: tuple[int, int],
    current_pan_deg: float,
    current_tilt_deg: float,
    limits: dict[str, float],
    invert_pan: bool = False,
    invert_tilt: bool = False,
    swap_axes: bool = DEFAULT_SWAP_AXES,
    deadband: float = 0.10,
    kp_pan: float = 1.5,
    kp_tilt: float = 1.3,
    max_step_deg: float = 0.5,
) -> tuple[float, float, tuple[float, float], tuple[float, float]]:
    """Compute bounded visual-servo pan/tilt command from target pixel offset."""
    width = max(2.0, float(frame_size[0]))
    height = max(2.0, float(frame_size[1]))
    cx, cy = width * 0.5, height * 0.5
    dx = float(target_px[0]) - cx
    dy = float(target_px[1]) - cy
    ex = max(-1.0, min(1.0, dx / cx))
    ey = max(-1.0, min(1.0, dy / cy))

    def _deadband_excess(err: float) -> float:
        mag = abs(err) - deadband
        if mag <= 0.0:
            return 0.0
        return math.copysign(mag, err)

    def _clamp(val: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, val))

    ax = _deadband_excess(ex)
    ay = _deadband_excess(ey)
    err_pan, err_tilt = (ay, ax) if swap_axes else (ax, ay)
    pan_sign = -DEFAULT_PAN_SIGN if invert_pan else DEFAULT_PAN_SIGN
    tilt_sign = -DEFAULT_TILT_SIGN if invert_tilt else DEFAULT_TILT_SIGN
    d_pan = _clamp(pan_sign * err_pan * kp_pan, -max_step_deg, max_step_deg)
    d_tilt = _clamp(tilt_sign * err_tilt * kp_tilt, -max_step_deg, max_step_deg)

    pan_min = float(limits.get("pan_min_deg", 65.0))
    pan_max = float(limits.get("pan_max_deg", 135.0))
    tilt_min = float(limits.get("tilt_min_deg", 0.0))
    tilt_max = float(limits.get("tilt_max_deg", 180.0))

    next_pan = round(_clamp(float(current_pan_deg) + d_pan, pan_min, pan_max), 1)
    next_tilt = round(_clamp(float(current_tilt_deg) + d_tilt, tilt_min, tilt_max), 1)
    return next_pan, next_tilt, (round(dx, 1), round(dy, 1)), (round(ex, 3), round(ey, 3))


class _PanTiltTracker:
    """Non-blocking background Pan-Tilt visual-servo client chasing target_id via /api/pantilt/*."""

    def __init__(
        self,
        api_url: str | None = None,
        *,
        target_id: int = 0,
        enabled: bool = True,
        patrol_enabled: bool = False,
        scan_once_enabled: bool = False,
        patrol_dwell_s: float = 0.45,
    ) -> None:
        self._explicit_base = self._normalize_base(api_url)
        self._opener = build_opener(ProxyHandler({}))
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._stop = threading.Event()

        self._scan_once_enabled = bool(scan_once_enabled)
        self._patrol_enabled = bool(patrol_enabled or self._scan_once_enabled)
        self._patrol_dwell_s = max(0.05, float(patrol_dwell_s))
        self._patrol_index = 0
        self._patrol_arrived_s: float | None = None
        self._scan_visited: set[int] = set()
        self._scan_completed_seq: int = 0
        self._track_started_s: float = time.monotonic()
        self._lost_search_dir: float = 1.0
        self._enabled = False if self._patrol_enabled else bool(enabled)
        self._target_id = int(target_id)
        self._invert_pan = False
        self._invert_tilt = False
        self._swap_axes = DEFAULT_SWAP_AXES
        self._speed = "normal"
        self._hold_only: bool = False
        self._recenter_requested = False
        self._goal_pan_deg: float | None = None
        self._goal_tilt_deg: float | None = None

        self._session: str | None = None
        self._base_url: str | None = None
        self._pantilt_mode: str | None = None
        self._pan_deg: float = 90.0
        self._tilt_deg: float = 90.0
        self._pan_f: float = 90.0
        self._tilt_f: float = 90.0
        self._vel_pan: float = 0.0
        self._vel_tilt: float = 0.0
        self._last_tick_s: float = time.monotonic()
        self._limits: dict[str, float] = {
            "pan_min_deg": 65.0,
            "pan_max_deg": 135.0,
            "tilt_min_deg": 0.0,
            "tilt_max_deg": 180.0,
        }
        self._target_px: tuple[float, float] | None = None
        self._frame_size: tuple[int, int] = (640, 480)
        self._last_seen_s: float = -1e9
        self._last_obs_s: float = 0.0
        self._last_send_s: float = 0.0
        self._retry_after: float = 0.0
        self._state: str = (
            "scanning"
            if self._scan_once_enabled
            else ("patrolling" if self._patrol_enabled else ("searching" if self._enabled else "off"))
        )
        self._locked: bool = False
        self._error_px: tuple[float, float] | None = None
        self._error_norm: tuple[float, float] | None = None
        self._commands_sent: int = 0
        self._error: str | None = None

        self._thread = threading.Thread(target=self._run, name="pantilt-tracker", daemon=True)
        self._thread.start()

    @staticmethod
    def _normalize_base(api_url: str | None) -> str | None:
        if not api_url:
            return None
        cleaned = api_url.rstrip("/")
        return cleaned[:-11] if cleaned.endswith("/api/vision") else cleaned

    def _candidate_bases(self) -> list[str]:
        if self._explicit_base:
            return [self._explicit_base]
        ports: list[str] = []
        env_port = os.environ.get("VISIONBOAT_API_PORT")
        if env_port:
            ports.append(env_port)
        ports.extend(["8796", "8794", "8793", "8780"])
        seen: set[str] = set()
        bases: list[str] = []
        for port in ports:
            if port not in seen:
                seen.add(port)
                bases.append(f"http://127.0.0.1:{port}")
        return bases

    def _post_json(self, url: str, payload: dict, *, timeout: float = 2.0) -> tuple[int, dict]:
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        req = Request(
            url,
            method="POST",
            data=body,
            headers={"Content-Type": "application/json", "Cache-Control": "no-store"},
        )
        with self._opener.open(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8", errors="ignore")
            data = json.loads(raw) if raw.strip() else {}
            return resp.status, data if isinstance(data, dict) else {}

    @classmethod
    def _patrol_waypoints(cls, limits: dict[str, float]) -> list[tuple[str, float, float]]:
        pan_min = float(limits.get("pan_min_deg", 65.0))
        pan_max = float(limits.get("pan_max_deg", 135.0))
        t_limits = cls._tracking_limits(limits)
        tilt_min = float(t_limits["tilt_min_deg"])
        tilt_max = float(t_limits["tilt_max_deg"])
        clamp_p = lambda v: round(max(pan_min, min(pan_max, v)), 1)
        clamp_t = lambda v: round(max(tilt_min, min(tilt_max, v)), 1)
        pan_far = clamp_p(max(pan_min + 5.0, 72.0))
        pan_mid = clamp_p(max(pan_min + 18.0, 88.0))
        pan_near = clamp_p(min(pan_max - 15.0, 104.0))
        tilt_left = clamp_t(42.0)
        tilt_mid = clamp_t(90.0)
        tilt_right = clamp_t(138.0)
        return [
            ("북 (N)", pan_far, tilt_left),
            ("동 (E)", pan_far, tilt_mid),
            ("남 (S)", pan_far, tilt_right),
            ("서-남 (SW)", pan_near, tilt_right),
            ("서 (W)", pan_near, tilt_mid),
            ("북-서 (NW)", pan_near, tilt_left),
            ("중앙 (C)", pan_mid, tilt_mid),
        ]

    @staticmethod
    def _tracking_limits(limits: dict[str, float]) -> dict[str, float]:
        eff = dict(limits)
        tilt_min = float(eff.get("tilt_min_deg", 0.0))
        tilt_max = float(eff.get("tilt_max_deg", 180.0))
        if tilt_max - tilt_min >= 140.0:
            eff["tilt_min_deg"] = max(tilt_min, 25.0)
            eff["tilt_max_deg"] = min(tilt_max, 155.0)
        return eff

    def update_observation(self, now_s: float, target_px: tuple[float, float] | None, frame_size: tuple[int, int]) -> None:
        with self._lock:
            self._frame_size = (int(frame_size[0]), int(frame_size[1]))
            self._last_obs_s = now_s
            if target_px is not None:
                self._target_px = (round(float(target_px[0]), 1), round(float(target_px[1]), 1))
                self._last_seen_s = now_s
            else:
                self._target_px = None
            self._event.set()

    def configure(
        self,
        *,
        enabled: bool | None = None,
        patrol_enabled: bool | None = None,
        scan_once: bool | None = None,
        patrol_dwell_s: float | None = None,
        hold_only: bool | None = None,
        target_id: int | None = None,
        invert_pan: bool | None = None,
        invert_tilt: bool | None = None,
        swap_axes: bool | None = None,
        speed: str | None = None,
        nudge_pan: float | None = None,
        nudge_tilt: float | None = None,
        recenter: bool = False,
    ) -> dict[str, object]:
        with self._lock:
            if patrol_dwell_s is not None:
                if (
                    isinstance(patrol_dwell_s, bool)
                    or not isinstance(patrol_dwell_s, (int, float))
                    or not math.isfinite(patrol_dwell_s)
                    or not 0.05 <= float(patrol_dwell_s) <= 10.0
                ):
                    raise ValueError("patrol_dwell_s must be between 0.05 and 10.0")
                self._patrol_dwell_s = float(patrol_dwell_s)
            if target_id is not None:
                if isinstance(target_id, bool) or not isinstance(target_id, int) or not 0 <= target_id <= 34:
                    raise ValueError("track_tag must be an integer between 0 and 34")
                if self._target_id != target_id:
                    self._target_id = target_id
                    self._target_px = None
                    self._last_seen_s = -1e9
            if invert_pan is not None:
                if not isinstance(invert_pan, bool):
                    raise ValueError("invert_pan must be a boolean")
                self._invert_pan = invert_pan
            if invert_tilt is not None:
                if not isinstance(invert_tilt, bool):
                    raise ValueError("invert_tilt must be a boolean")
                self._invert_tilt = invert_tilt
            if swap_axes is not None:
                if not isinstance(swap_axes, bool):
                    raise ValueError("swap_axes must be a boolean")
                self._swap_axes = swap_axes
            if speed is not None:
                if not isinstance(speed, str) or speed not in SPEED_PRESETS:
                    raise ValueError(f"speed must be one of {tuple(SPEED_PRESETS.keys())}")
                self._speed = speed
            if nudge_pan is not None:
                if isinstance(nudge_pan, bool) or not isinstance(nudge_pan, (int, float)) or not math.isfinite(nudge_pan):
                    raise ValueError("nudge_pan must be a finite number")
                delta = max(-30.0, min(30.0, float(nudge_pan)))
                base_pan = self._goal_pan_deg if self._goal_pan_deg is not None else self._pan_deg
                lo, hi = self._limits["pan_min_deg"], self._limits["pan_max_deg"]
                self._goal_pan_deg = round(max(lo, min(hi, base_pan + delta)), 1)
                if self._goal_tilt_deg is None:
                    self._goal_tilt_deg = round(self._tilt_deg, 1)
                self._retry_after = 0.0
                self._error = None
            if nudge_tilt is not None:
                if isinstance(nudge_tilt, bool) or not isinstance(nudge_tilt, (int, float)) or not math.isfinite(nudge_tilt):
                    raise ValueError("nudge_tilt must be a finite number")
                delta = max(-30.0, min(30.0, float(nudge_tilt)))
                base_tilt = self._goal_tilt_deg if self._goal_tilt_deg is not None else self._tilt_deg
                lo, hi = self._limits["tilt_min_deg"], self._limits["tilt_max_deg"]
                self._goal_tilt_deg = round(max(lo, min(hi, base_tilt + delta)), 1)
                if self._goal_pan_deg is None:
                    self._goal_pan_deg = round(self._pan_deg, 1)
                self._retry_after = 0.0
                self._error = None
            if enabled is not None:
                if not isinstance(enabled, bool):
                    raise ValueError("track_enabled must be a boolean")
                self._enabled = enabled
                if enabled:
                    self._hold_only = False
                    self._track_started_s = time.monotonic()
                    if patrol_enabled is not True and scan_once is not True:
                        self._patrol_enabled = False
                        self._scan_once_enabled = False
                        self._scan_visited.clear()
                        self._patrol_arrived_s = None
                    self._retry_after = 0.0
                    self._error = None
                    self._state = "locked" if (time.monotonic() - self._last_seen_s) < 0.75 else "searching"
                else:
                    self._state = "patrolling" if self._patrol_enabled else ("held" if self._hold_only else "off")
                    self._locked = False
                    self._error_px = None
                    self._error_norm = None
            if hold_only is not None:
                if not isinstance(hold_only, bool):
                    raise ValueError("hold_only must be a boolean")
                self._hold_only = hold_only
                if hold_only:
                    self._enabled = False
                    self._patrol_enabled = False
                    self._scan_once_enabled = False
                    self._scan_visited.clear()
                    self._patrol_arrived_s = None
                    self._locked = False
                    self._vel_pan = 0.0
                    self._vel_tilt = 0.0
                    self._error_px = None
                    self._error_norm = None
                    self._state = "held"
                    self._retry_after = 0.0
                    self._error = None
                elif not self._enabled and not self._patrol_enabled:
                    self._state = "off"
            if scan_once is not None:
                if not isinstance(scan_once, bool):
                    raise ValueError("scan_once must be a boolean")
                self._scan_once_enabled = scan_once
                self._scan_visited.clear()
                self._patrol_arrived_s = None
                if scan_once:
                    self._patrol_index = 0
                    self._patrol_enabled = True
                    self._hold_only = False
                    self._enabled = False
                    self._locked = False
                    self._error_px = None
                    self._error_norm = None
                    self._retry_after = 0.0
                    self._error = None
                    self._state = "scanning"
                elif not self._patrol_enabled and not self._enabled and not self._hold_only:
                    self._state = "off"
            if patrol_enabled is not None:
                if not isinstance(patrol_enabled, bool):
                    raise ValueError("patrol_enabled must be a boolean")
                self._patrol_enabled = patrol_enabled
                self._patrol_arrived_s = None
                if not patrol_enabled:
                    self._scan_once_enabled = False
                    self._scan_visited.clear()
                if patrol_enabled:
                    self._hold_only = False
                    self._enabled = False
                    self._locked = False
                    self._error_px = None
                    self._error_norm = None
                    self._retry_after = 0.0
                    self._error = None
                    self._state = "scanning" if self._scan_once_enabled else "patrolling"
                elif not self._enabled and not self._hold_only:
                    self._state = "off"
            if recenter:
                self._recenter_requested = True
                self._goal_pan_deg = round((self._limits["pan_min_deg"] + self._limits["pan_max_deg"]) * 0.5, 1)
                self._goal_tilt_deg = round((self._limits["tilt_min_deg"] + self._limits["tilt_max_deg"]) * 0.5, 1)
                self._retry_after = 0.0
                self._error = None
            self._event.set()
            return self._snapshot_locked()

    def _snapshot_locked(self) -> dict[str, object]:
        waypoints = self._patrol_waypoints(self._limits)
        wp_idx = self._patrol_index % len(waypoints) if waypoints else 0
        settled = bool(abs(self._vel_pan) < 1.2 and abs(self._vel_tilt) < 1.2)
        return {
            "enabled": self._enabled,
            "patrol_enabled": self._patrol_enabled,
            "scan_once_enabled": self._scan_once_enabled,
            "scan_completed_seq": self._scan_completed_seq,
            "scan_once_progress": f"{len(self._scan_visited)}/{len(waypoints)}",
            "patrol_sector": waypoints[wp_idx][0] if waypoints else None,
            "patrol_waypoint_index": wp_idx,
            "patrol_waypoint_count": len(waypoints),
            "hold_only": self._hold_only,
            "target_id": self._target_id,
            "state": self._state,
            "locked": self._locked,
            "settled": settled,
            "connected": self._session is not None,
            "pantilt_mode": self._pantilt_mode,
            "pan_deg": round(self._pan_deg, 1),
            "tilt_deg": round(self._tilt_deg, 1),
            "vel_pan_dps": round(self._vel_pan, 2),
            "vel_tilt_dps": round(self._vel_tilt, 2),
            "limits": dict(self._limits),
            "target_px": list(self._target_px) if self._target_px is not None else None,
            "error_px": list(self._error_px) if self._error_px is not None else None,
            "error_norm": list(self._error_norm) if self._error_norm is not None else None,
            "invert_pan": self._invert_pan,
            "invert_tilt": self._invert_tilt,
            "swap_axes": self._swap_axes,
            "speed": self._speed,
            "commands_sent": self._commands_sent,
            "error": self._error,
        }

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            return self._snapshot_locked()

    def stop(self) -> None:
        self._stop.set()
        self._event.set()
        self._thread.join(timeout=1.5)
        with self._lock:
            session = self._session
            base = self._base_url
            self._session = None
        if session and base:
            try:
                self._post_json(f"{base}/api/pantilt/release", {"session": session})
            except (URLError, OSError, ValueError):
                pass

    def _release_session(self, base: str | None, session: str | None) -> None:
        if session and base:
            try:
                self._post_json(f"{base}/api/pantilt/release", {"session": session})
            except (URLError, OSError, ValueError):
                pass
        with self._lock:
            if self._session == session:
                self._session = None

    def _connect(self, now: float) -> None:
        bases = ([self._base_url] if self._base_url else []) + [
            b for b in self._candidate_bases() if b != self._base_url
        ]
        last_err: str | None = None
        for base in bases:
            try:
                status, data = self._post_json(f"{base}/api/pantilt/connect", {}, timeout=7.0)
                if status == 200 and isinstance(data.get("session"), str):
                    limits = data.get("limits")
                    with self._lock:
                        self._base_url = base
                        self._session = data["session"]
                        self._pantilt_mode = data.get("mode") if isinstance(data.get("mode"), str) else None
                        if isinstance(data.get("pan_deg"), (int, float)):
                            self._pan_deg = float(data["pan_deg"])
                        if isinstance(data.get("tilt_deg"), (int, float)):
                            self._tilt_deg = float(data["tilt_deg"])
                        self._pan_f = self._pan_deg
                        self._tilt_f = self._tilt_deg
                        self._vel_pan = 0.0
                        self._vel_tilt = 0.0
                        self._last_tick_s = time.monotonic()
                        if isinstance(limits, dict):
                            for key in ("pan_min_deg", "pan_max_deg", "tilt_min_deg", "tilt_max_deg"):
                                if isinstance(limits.get(key), (int, float)):
                                    self._limits[key] = float(limits[key])
                        self._pan_deg = max(self._limits["pan_min_deg"], min(self._limits["pan_max_deg"], self._pan_deg))
                        self._tilt_deg = max(self._limits["tilt_min_deg"], min(self._limits["tilt_max_deg"], self._tilt_deg))
                        self._pan_f = max(self._limits["pan_min_deg"], min(self._limits["pan_max_deg"], self._pan_f))
                        self._tilt_f = max(self._limits["tilt_min_deg"], min(self._limits["tilt_max_deg"], self._tilt_f))
                        self._error = None
                        self._retry_after = 0.0
                    return
            except HTTPError as exc:
                last_err = f"HTTP {exc.code}"
            except (URLError, OSError, ValueError) as exc:
                last_err = str(exc)
        with self._lock:
            self._retry_after = now + 2.0
            self._error = f"팬틸트 연결 대기 ({last_err})" if last_err else "팬틸트 연결 대기 (브리지 미응답)"

    def _run(self) -> None:
        while not self._stop.is_set():
            self._event.wait(timeout=0.04)
            self._event.clear()
            if self._stop.is_set():
                break

            now = time.monotonic()
            with self._lock:
                enabled = self._enabled
                patrol_enabled = self._patrol_enabled
                patrol_dwell_s = self._patrol_dwell_s
                hold_only = self._hold_only
                recenter = self._recenter_requested
                goal_pan = self._goal_pan_deg
                goal_tilt = self._goal_tilt_deg
                session = self._session
                base = self._base_url
                target_px = self._target_px
                frame_size = self._frame_size
                last_seen = self._last_seen_s
                pan_deg = self._pan_deg
                tilt_deg = self._tilt_deg
                pan_f = self._pan_f
                tilt_f = self._tilt_f
                vel_pan = self._vel_pan
                vel_tilt = self._vel_tilt
                last_tick = self._last_tick_s
                limits = dict(self._limits)
                inv_pan = self._invert_pan
                inv_tilt = self._invert_tilt
                swap_axes = self._swap_axes
                speed = self._speed
                last_send = self._last_send_s
                retry_after = self._retry_after

            manual_active = recenter or goal_pan is not None or goal_tilt is not None
            active_session = enabled or hold_only or patrol_enabled or manual_active
            if not active_session:
                if session and base:
                    self._release_session(base, session)
                with self._lock:
                    self._state = "off"
                    self._locked = False
                    self._vel_pan = 0.0
                    self._vel_tilt = 0.0
                    self._error_px = None
                    self._error_norm = None
                continue

            if session is None:
                if now >= retry_after:
                    self._connect(now)
                continue

            if hold_only and not enabled and not patrol_enabled and not manual_active:
                with self._lock:
                    self._state = "held"
                    self._locked = False
                    self._vel_pan = 0.0
                    self._vel_tilt = 0.0
                    self._error_px = None
                    self._error_norm = None
                if (now - last_send) < 0.60:
                    continue
                cmd_pan = round(max(limits["pan_min_deg"], min(limits["pan_max_deg"], pan_deg)), 1)
                cmd_tilt = round(max(limits["tilt_min_deg"], min(limits["tilt_max_deg"], tilt_deg)), 1)
                try:
                    status, data = self._post_json(
                        f"{base}/api/pantilt/set",
                        {"session": session, "pan_deg": cmd_pan, "tilt_deg": cmd_tilt},
                    )
                    if status == 200:
                        with self._lock:
                            self._pan_deg = float(data.get("pan_deg", cmd_pan))
                            self._tilt_deg = float(data.get("tilt_deg", cmd_tilt))
                            self._last_send_s = time.monotonic()
                            self._commands_sent += 1
                            self._error = None
                except HTTPError as exc:
                    with self._lock:
                        self._session = None
                        if exc.code == 409:
                            self._hold_only = False
                            self._state = "off"
                            self._error = "수동 팬틸트 제어가 활성화되어 홀드를 중지했습니다."
                        else:
                            self._retry_after = time.monotonic() + 2.0
                            self._error = f"팬틸트 홀드 실패 (HTTP {exc.code})"
                except (URLError, OSError, ValueError) as exc:
                    with self._lock:
                        self._session = None
                        self._retry_after = time.monotonic() + 2.0
                        self._error = f"팬틸트 통신 오류 ({exc})"
                continue

            dt = now - last_tick
            if dt < 0.045:
                continue
            dt = max(0.01, min(0.15, dt))

            is_fresh = target_px is not None and (now - last_seen) < 0.55
            track_limits = self._tracking_limits(limits)
            manual_done = False

            if manual_active:
                target_p = (
                    goal_pan
                    if goal_pan is not None
                    else round((limits["pan_min_deg"] + limits["pan_max_deg"]) * 0.5, 1)
                )
                target_t = (
                    goal_tilt
                    if goal_tilt is not None
                    else round((limits["tilt_min_deg"] + limits["tilt_max_deg"]) * 0.5, 1)
                )
                dp_rem = target_p - pan_f
                dt_rem = target_t - tilt_f
                des_vp = max(-20.0, min(20.0, dp_rem * 2.5)) if abs(dp_rem) > 0.1 else 0.0
                des_vt = max(-20.0, min(20.0, dt_rem * 2.5)) if abs(dt_rem) > 0.1 else 0.0
                dv_max = 50.0 * dt
                next_vp = vel_pan + max(-dv_max, min(dv_max, des_vp - vel_pan))
                next_vt = vel_tilt + max(-dv_max, min(dv_max, des_vt - vel_tilt))
                next_pan_f = max(limits["pan_min_deg"], min(limits["pan_max_deg"], pan_f + next_vp * dt))
                next_tilt_f = max(limits["tilt_min_deg"], min(limits["tilt_max_deg"], tilt_f + next_vt * dt))
                if abs(target_p - next_pan_f) <= 0.25 and abs(target_t - next_tilt_f) <= 0.25:
                    next_pan_f = target_p
                    next_tilt_f = target_t
                    next_vp = 0.0
                    next_vt = 0.0
                    manual_done = True
                with self._lock:
                    self._pan_f = next_pan_f
                    self._tilt_f = next_tilt_f
                    self._vel_pan = next_vp
                    self._vel_tilt = next_vt
                    self._last_tick_s = now
            elif patrol_enabled:
                waypoints = self._patrol_waypoints(limits)
                with self._lock:
                    wp_idx = self._patrol_index % len(waypoints)
                    _sector_name, wp_pan, wp_tilt = waypoints[wp_idx]
                    arrived_at = self._patrol_arrived_s
                    scan_once = self._scan_once_enabled
                    visited = set(self._scan_visited)
                dp_rem = wp_pan - pan_f
                dt_rem = wp_tilt - tilt_f
                preset = SPEED_PRESETS.get(speed, SPEED_PRESETS["normal"])
                max_vel = min(32.0, preset["max_vel"])
                max_accel = min(75.0, preset["max_accel"])
                scan_completed = False
                if abs(dp_rem) <= 1.2 and abs(dt_rem) <= 1.2:
                    des_vp = 0.0
                    des_vt = 0.0
                    if arrived_at is None:
                        arrived_at = now
                    if (now - arrived_at) >= patrol_dwell_s:
                        if scan_once:
                            visited.add(wp_idx)
                            if len(visited) >= len(waypoints):
                                scan_completed = True
                            else:
                                wp_idx = (wp_idx + 1) % len(waypoints)
                        else:
                            wp_idx = (wp_idx + 1) % len(waypoints)
                        arrived_at = None
                else:
                    arrived_at = None
                    des_vp = max(-max_vel, min(max_vel, dp_rem * 2.2))
                    des_vt = max(-max_vel, min(max_vel, dt_rem * 2.2))
                dv_max = max_accel * dt
                next_vp = vel_pan + max(-dv_max, min(dv_max, des_vp - vel_pan))
                next_vt = vel_tilt + max(-dv_max, min(dv_max, des_vt - vel_tilt))
                next_pan_f = max(limits["pan_min_deg"], min(limits["pan_max_deg"], pan_f + next_vp * dt))
                next_tilt_f = max(track_limits["tilt_min_deg"], min(track_limits["tilt_max_deg"], tilt_f + next_vt * dt))
                with self._lock:
                    self._pan_f = next_pan_f
                    self._tilt_f = next_tilt_f
                    self._vel_pan = next_vp
                    self._vel_tilt = next_vt
                    self._patrol_index = wp_idx
                    self._patrol_arrived_s = arrived_at
                    self._last_tick_s = now
                    if scan_once:
                        self._scan_visited = visited
                    if scan_completed:
                        self._scan_once_enabled = False
                        self._patrol_enabled = False
                        self._enabled = True
                        self._track_started_s = now
                        self._scan_completed_seq += 1
                        self._state = "searching"
                    else:
                        self._state = "scanning" if scan_once else "patrolling"
                    self._locked = False
                    self._error_px = None
                    self._error_norm = None
            else:
                next_pan_f, next_tilt_f, next_vp, next_vt, err_px, err_norm = compute_smooth_gimbal_step(
                    target_px=target_px if is_fresh else None,
                    frame_size=frame_size,
                    current_pan_deg=pan_f,
                    current_tilt_deg=tilt_f,
                    vel_pan_dps=vel_pan,
                    vel_tilt_dps=vel_tilt,
                    dt_s=dt,
                    limits=track_limits,
                    invert_pan=inv_pan,
                    invert_tilt=inv_tilt,
                    swap_axes=swap_axes,
                    speed=speed,
                )
                with self._lock:
                    lost_long = (
                        not is_fresh
                        and (now - last_seen) >= 2.0
                        and (now - self._track_started_s) >= 2.0
                    )
                    search_dir = self._lost_search_dir
                if lost_long and abs(next_vp) < 0.5 and abs(next_vt) < 0.5:
                    t_mid = round((track_limits["tilt_min_deg"] + track_limits["tilt_max_deg"]) * 0.5, 1)
                    if next_tilt_f >= track_limits["tilt_max_deg"] - 4.0:
                        search_dir = -1.0
                    elif next_tilt_f <= track_limits["tilt_min_deg"] + 4.0:
                        search_dir = 1.0
                    des_vt_s = 12.0 * search_dir
                    dv_s = 30.0 * dt
                    next_vt = vel_tilt + max(-dv_s, min(dv_s, des_vt_s - vel_tilt))
                    next_tilt_f = max(
                        track_limits["tilt_min_deg"],
                        min(track_limits["tilt_max_deg"], tilt_f + next_vt * dt),
                    )
                    pan_target = max(limits["pan_min_deg"], min(limits["pan_max_deg"], 86.0))
                    next_vp = max(-8.0, min(8.0, (pan_target - pan_f) * 1.5))
                    next_pan_f = max(limits["pan_min_deg"], min(limits["pan_max_deg"], pan_f + next_vp * dt))
                else:
                    search_dir = self._lost_search_dir
                with self._lock:
                    self._pan_f = next_pan_f
                    self._tilt_f = next_tilt_f
                    self._vel_pan = next_vp
                    self._vel_tilt = next_vt
                    self._lost_search_dir = search_dir
                    self._last_tick_s = now
                    if is_fresh and target_px is not None:
                        self._state = "locked"
                        self._locked = True
                        self._error_px = err_px
                        self._error_norm = err_norm
                    else:
                        self._state = "searching"
                        self._locked = False
                        self._error_px = None
                        self._error_norm = None

            moved = abs(next_pan_f - pan_deg) >= 0.35 or abs(next_tilt_f - tilt_deg) >= 0.35
            keepalive = (now - last_send) >= 0.60
            should_send = ((now - last_send) >= 0.05 and moved) or keepalive or manual_done
            if not should_send:
                continue

            cmd_pan = round(next_pan_f, 1)
            cmd_tilt = round(next_tilt_f, 1)
            try:
                status, data = self._post_json(
                    f"{base}/api/pantilt/set",
                    {"session": session, "pan_deg": cmd_pan, "tilt_deg": cmd_tilt},
                )
                if status == 200:
                    with self._lock:
                        self._pan_deg = float(data.get("pan_deg", cmd_pan))
                        self._tilt_deg = float(data.get("tilt_deg", cmd_tilt))
                        if abs(self._pan_deg - self._pan_f) > 2.0:
                            self._pan_f = self._pan_deg
                        if abs(self._tilt_deg - self._tilt_f) > 2.0:
                            self._tilt_f = self._tilt_deg
                        self._last_send_s = time.monotonic()
                        self._commands_sent += 1
                        if manual_active and manual_done:
                            self._recenter_requested = False
                            self._goal_pan_deg = None
                            self._goal_tilt_deg = None
                        self._error = None
                    if not enabled and manual_active and manual_done:
                        self._release_session(base, session)
            except HTTPError as exc:
                if exc.code == 409:
                    with self._lock:
                        self._session = None
                        self._recenter_requested = False
                        self._goal_pan_deg = None
                        self._goal_tilt_deg = None
                        self._enabled = False
                        self._patrol_enabled = False
                        self._patrol_arrived_s = None
                        self._state = "off"
                        self._locked = False
                        self._error = "수동 팬틸트 제어가 활성화되어 자동 추격을 중지했습니다."
                else:
                    with self._lock:
                        self._session = None
                        self._recenter_requested = False
                        self._goal_pan_deg = None
                        self._goal_tilt_deg = None
                        self._retry_after = time.monotonic() + 2.0
                        self._error = f"팬틸트 명령 실패 (HTTP {exc.code})"
            except (URLError, OSError, ValueError) as exc:
                with self._lock:
                    self._session = None
                    self._recenter_requested = False
                    self._goal_pan_deg = None
                    self._goal_tilt_deg = None
                    self._retry_after = time.monotonic() + 2.0
                    self._error = f"팬틸트 통신 오류 ({exc})"


def _extract_target_pixel(
    result,
    tag_corners: dict[int, np.ndarray],
    rule_box: tuple[int, int, int, int] | None = None,
    frame_size: tuple[int, int] | None = None,
) -> tuple[float, float] | None:
    def _clamp_px(pt: tuple[float, float] | None) -> tuple[float, float] | None:
        if pt is None or frame_size is None:
            return pt
        fw, fh = int(frame_size[0]), int(frame_size[1])
        if fw <= 0 or fh <= 0:
            return None
        return (
            max(0.0, min(float(fw - 1), float(pt[0]))),
            max(0.0, min(float(fh - 1), float(pt[1]))),
        )

    if rule_box is not None:
        x1, y1, x2, y2 = rule_box
        cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        tag_regions = [np.asarray(corners, dtype=np.float32) for corners in tag_corners.values()]
        if not any(cv2.pointPolygonTest(region, (cx, cy), False) >= 0 for region in tag_regions):
            return _clamp_px((float(cx), float(y2)))
    if result is not None:
        contact = battery_contact(result, tag_corners.values())
        if contact is not None:
            return _clamp_px(contact)
        if result.boxes is not None and len(result.boxes):
            tag_regions = [np.asarray(corners, dtype=np.float32) for corners in tag_corners.values()]
            confs = result.boxes.conf.tolist()
            xyxy = result.boxes.xyxy.tolist()
            for idx in sorted(range(len(confs)), key=confs.__getitem__, reverse=True):
                x1, y1, x2, y2 = xyxy[idx]
                cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                if any(cv2.pointPolygonTest(region, (cx, cy), False) >= 0 for region in tag_regions):
                    continue
                return _clamp_px((float(cx), float(y2)))
    if 20 in tag_corners:
        center = tag_corners[20].mean(axis=0)
        return _clamp_px((float(center[0]), float(center[1])))
    return None


def compute_projection_valid(
    cal_info: dict[str, object],
    *,
    visible_anchor_ids: list[int],
    cal_updated_this_frame: bool,
    servo_delta_deg: float,
    servo_moving: bool = False,
    cal_locked: bool = False,
) -> bool:
    """Reject stale extrinsics when visible anchor calibration failed or servo moved off anchor."""
    if not cal_info.get("calibrated"):
        return False
    reproj = cal_info.get("reproj_px")
    reproj_ok = reproj is None or float(reproj) <= 12.0
    if not reproj_ok:
        return False
    map_frozen = bool(cal_info.get("map_frozen"))
    update_mode = cal_info.get("update_mode")
    mount_ready = bool(
        cal_info.get("mount_fixed")
        or map_frozen
        or cal_locked
        or len(visible_anchor_ids) >= 2
    )
    if not mount_ready:
        return False
    if visible_anchor_ids and not cal_updated_this_frame and not cal_locked:
        if map_frozen and update_mode == "servo_kinematics" and not servo_moving:
            return True
        if servo_delta_deg > 1.5 or servo_moving or update_mode == "stale":
            return False
        return True
    if cal_updated_this_frame:
        return True
    if map_frozen and update_mode == "servo_kinematics" and not servo_moving:
        return True
    return bool(not visible_anchor_ids and (cal_locked or (servo_delta_deg <= 1.5 and not servo_moving)))


def _load_base_calibration(
    cal_path: Path | None,
    *,
    fixed_tag_mm: float | None = None,
    boat_tag_mm: float | None = None,
    intrinsics_path: Path | None = None,
) -> Calibration:
    env_fixed = os.environ.get("VISIONBOAT_FIXED_TAG_MM")
    env_boat = os.environ.get("VISIONBOAT_BOAT_TAG_MM")
    eff_fixed_mm = fixed_tag_mm if fixed_tag_mm is not None else (float(env_fixed) if env_fixed else None)
    eff_boat_mm = boat_tag_mm if boat_tag_mm is not None else (float(env_boat) if env_boat else None)

    for candidate_path in (cal_path, VISION_DIR / "layout.json"):
        if candidate_path is not None and candidate_path.is_file():
            try:
                data = json.loads(candidate_path.read_text(encoding="utf-8"))
                if data.get("world_tags") and data.get("camera_matrix"):
                    if eff_boat_mm is not None and eff_boat_mm > 0 and isinstance(data.get("boat"), dict):
                        data["boat"]["tag_size_m"] = eff_boat_mm / 1000.0
                    return Calibration.from_dict(data)
            except Exception:
                pass
    kwargs: dict[str, float] = {}
    if eff_fixed_mm is not None and eff_fixed_mm > 0:
        kwargs["fixed_tag_size_m"] = eff_fixed_mm / 1000.0
    if eff_boat_mm is not None and eff_boat_mm > 0:
        kwargs["boat_tag_size_m"] = eff_boat_mm / 1000.0
    base = default_cardinal_calibration(**kwargs)

    eff_intr_path = intrinsics_path if intrinsics_path is not None else (VISION_DIR / "intrinsics.local.json")
    if eff_intr_path is not None and eff_intr_path.is_file():
        try:
            idata = json.loads(eff_intr_path.read_text(encoding="utf-8"))
            fs = idata.get("frame_size_px")
            k_mat = idata.get("camera_matrix")
            d_coeffs = idata.get("dist_coeffs", [])
            if isinstance(fs, list) and len(fs) == 2 and k_mat is not None:
                mat = np.asarray(k_mat, dtype=np.float64).reshape(3, 3)
                dist = np.asarray(d_coeffs, dtype=np.float64).reshape(-1)
                if np.isfinite(mat).all() and mat[0, 0] > 0 and mat[1, 1] > 0 and np.isfinite(dist).all():
                    return Calibration(
                        (int(fs[0]), int(fs[1])),
                        mat,
                        dist,
                        base.world_tags,
                        base.boat_id,
                        base.boat_tag_size_m,
                        base.boat_forward_yaw_deg,
                        base.boat_reference_offset_m,
                        base.water_z_m,
                        base.tag_family,
                        base.max_reprojection_error_px,
                        base.tank_bounds_xy_m,
                    )
        except Exception:
            pass
    return base


def _infer_fixed_tag_size_m(cal: Calibration) -> float:
    for pts in cal.world_tags.values():
        side = float(np.linalg.norm(pts[1] - pts[0]))
        if math.isfinite(side) and side > 1e-3:
            return side
    return 0.08


def _infer_floor_z_m(cal: Calibration) -> float:
    zs = [float(pts[:, 2].mean()) for pts in cal.world_tags.values()]
    return sum(zs) / len(zs) if zs else -0.21


class CameraWorker:
    def __init__(
        self,
        camera: int | str = "auto",
        model_key: str = "rescue-yolo",
        conf: float = 0.35,
        imgsz: int | None = None,
        family: str = "DICT_APRILTAG_25h9",
        calibration_path: Path | None = None,
        recalibrate_interval_s: float = 0.25,
        api_url: str | None = None,
        track_tag: int = 0,
        track_enabled: bool | None = None,
        patrol_enabled: bool = False,
        scan_once: bool = False,
        fixed_tag_mm: float | None = None,
        boat_tag_mm: float | None = None,
        frozen_map_path: Path | None = None,
        autoload_frozen_map: bool = True,
        intrinsics_path: Path | None = None,
        sessions_dir: Path | str | None = None,
        rotate_deg: int = 90,
    ) -> None:
        if rotate_deg not in (0, 90, 180, 270):
            raise ValueError("rotate_deg must be one of 0, 90, 180, 270")
        self._lock = threading.Lock()
        self._frame_ready = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._base_calibration = _load_base_calibration(
            calibration_path,
            fixed_tag_mm=fixed_tag_mm,
            boat_tag_mm=boat_tag_mm,
            intrinsics_path=intrinsics_path,
        )
        self._frozen_map_path: Path | None = (
            Path(frozen_map_path)
            if frozen_map_path is not None
            else (VISION_DIR / "frozen_map.local.json")
        )
        self._autoload_frozen_map: bool = bool(autoload_frozen_map and not scan_once and not patrol_enabled)
        self._bucket_last_added: dict[tuple[object, ...], tuple[float, int]] = {}
        self._fixed_tag_size_m = (
            float(fixed_tag_mm) / 1000.0
            if fixed_tag_mm is not None and fixed_tag_mm > 0
            else _infer_fixed_tag_size_m(self._base_calibration)
        )
        self._floor_z_m = _infer_floor_z_m(self._base_calibration)
        anchor_xy = {
            int(tid): (float(corners[:, 0].mean()), float(corners[:, 1].mean()))
            for tid, corners in self._base_calibration.world_tags.items()
        }
        self._world_map = GlobalWorldMap(tank_radius_m=0.60, anchor_world_xy=anchor_xy, target_static=True)
        self._map_builder: StaticMapBuilder | None = None
        self._frozen_map: FrozenStaticMap | None = None
        self._reloc_mismatch_streak: int = 0
        self._reloc_last_err_m: float | None = None
        self._pending_expansion_frames: dict[int, list[ScanFrame]] = {}
        self._pending_expansion_last_t: dict[int, float] = {}
        self._last_autofreeze_try_s: float = -1e9
        self._map_scan_status: dict[str, object] = {
            "state": "scanning" if scan_once else "idle",
            "frame_count": 0,
            "covisible_frames": 0,
            "seen_tag_ids": [],
            "co_visible_edges": [],
            "isolated_registered_ids": [],
            "pair_distances_m": {},
            "live_pair_distances_m": {},
            "relocation_detected": False,
            "loaded_from_disk": False,
            "saved_path": None,
            "rms_px": None,
            "servo_rms_deg": None,
            "error": None,
        }
        self._last_scan_completed_seq: int = 0
        self._pending_freeze_map: bool = False
        self._pending_unfreeze_map: bool = False
        self._pending_reset_builder: bool = False
        self._last_cal_servo: tuple[float, float] | None = None
        self._last_cal_count: int = 0
        self._recal_interval_s = max(0.2, float(recalibrate_interval_s))
        self._vision: BoatVision | None = None
        self._vision_size: tuple[int, int] | None = None
        self._force_recalibrate = False
        self._calibration_locked = False
        self._publisher = _VisionPublisher(api_url)
        initial_track_enabled = (track_tag >= 0) if track_enabled is None else bool(track_enabled)
        self._tracker = _PanTiltTracker(
            api_url,
            target_id=max(0, int(track_tag)),
            enabled=initial_track_enabled,
            patrol_enabled=patrol_enabled,
            scan_once_enabled=scan_once,
            patrol_dwell_s=0.75 if scan_once else 0.45,
        )
        self._model_load_gen = 0
        self._model_loading = False
        self._pending_loaded_bundle: tuple[str, object | None, list[int] | None, int, str | None] | None = None

        self._models = available_models()
        valid_keys = {entry["key"] for entry in self._models}
        if model_key not in valid_keys:
            model_key = "none" if "none" in valid_keys else next(iter(valid_keys))

        self._camera_spec: int | str = camera
        initial_cam = find_usb_camera_index() if str(camera) in ("auto", "usb") else int(camera)
        self._camera = initial_cam
        self._model_key = model_key
        self._conf = conf
        self._rotate_deg = int(rotate_deg)
        self._imgsz_override = imgsz
        self._family = family

        self._pending_camera: int | None = None
        self._pending_model: str | None = None
        self._pending_conf: float | None = None
        self._pending_rotate: int | None = None

        self._latest_jpeg: bytes | None = None
        self._frame_seq = 0
        self._available_cameras = discover_cameras()
        self._sessions_dir = (
            Path(sessions_dir).expanduser() if sessions_dir is not None else (ROOT_DIR / "logs" / "vision_sessions")
        )
        self._recorder: VisionSessionRecorder | None = None
        self._record_target_fps: float | None = None
        self._last_session_dir: str | None = None
        self._last_record_summary: dict | None = None
        self._status: dict = {
            "running": False,
            "camera": initial_cam,
            "resolution": [0, 0],
            "fps": 0.0,
            "family": family,
            "model": model_key,
            "model_loading": False,
            "conf": conf,
            "rotate_deg": self._rotate_deg,
            "available_models": self._models,
            "available_cameras": self._available_cameras,
            "tags": [],
            "detections": [],
            "calibration": {
                "calibrated": False,
                "locked": False,
                "anchor_tags": [],
                "anchor_count": 0,
                "visible_anchor_tags": [],
                "missing_anchor_tags": [1, 2, 3, 4],
                "placement_status": "error",
                "reproj_px": None,
                "age_s": None,
                "interval_s": self._recal_interval_s,
                "count": 0,
                "cam_xyz": None,
                "camera_pose": None,
            },
            "camera_pose": None,
            "boat_pose": None,
            "target_pose": None,
            "world_map": self._world_map.snapshot(),
            "map_scan": dict(self._map_scan_status),
            "tracking": self._tracker.snapshot(),
            "vision_bridge": self._publisher.snapshot(),
            "recording": self._recording_snapshot(),
            "error": None,
        }
        self._loaded_models: dict[tuple[str, str, tuple[str, ...] | None], object] = {}

    def _build_and_freeze_map_locked(self) -> dict[str, object]:
        builder = self._map_builder
        vision = self._vision
        if builder is None or vision is None:
            self._map_scan_status = {
                **self._map_scan_status,
                "state": "error",
                "error": "비전 캘리브레이션이 아직 초기화되지 않았습니다.",
            }
            return dict(self._map_scan_status)
        prog = builder.progress()
        frozen = builder.build()
        if frozen is None:
            self._map_scan_status = {
                "state": "error",
                "frame_count": prog["frame_count"],
                "covisible_frames": prog["covisible_frames"],
                "seen_tag_ids": prog["seen_tag_ids"],
                "co_visible_edges": prog["co_visible_edges"],
                "isolated_registered_ids": [],
                "loaded_from_disk": False,
                "saved_path": None,
                "rms_px": None,
                "servo_rms_deg": None,
                "error": "2개 이상 동시 관측된 바닥 태그가 부족해 글로벌 맵 동결에 실패했습니다.",
            }
            return dict(self._map_scan_status)
        if self._vision_size is not None:
            frozen = replace(frozen, frame_size_px=self._vision_size)
        saved_path_str: str | None = None
        if self._frozen_map_path is not None:
            try:
                save_frozen_map(self._frozen_map_path, frozen)
                saved_path_str = self._frozen_map_path.name
            except OSError:
                saved_path_str = None
        vision.apply_frozen_map(frozen)
        self._world_map.set_frozen_static_map(frozen)
        self._frozen_map = frozen
        self._reloc_mismatch_streak = 0
        self._reloc_last_err_m = None
        self._pending_expansion_frames.clear()
        self._pending_expansion_last_t.clear()
        self._last_cal_count = int(vision.calibration_count)
        self._force_recalibrate = False
        servo_rms = frozen.servo_kinematics.rms_deg if frozen.servo_kinematics is not None else None
        self._map_scan_status = {
            "state": "frozen",
            "frame_count": frozen.frame_count,
            "covisible_frames": prog["covisible_frames"],
            "seen_tag_ids": frozen.mapped_ids,
            "co_visible_edges": [list(e) for e in frozen.co_visible_edges],
            "isolated_registered_ids": list(frozen.isolated_registered_ids),
            "pair_distances_m": frozen.pair_distances_m(),
            "live_pair_distances_m": dict(self._map_scan_status.get("live_pair_distances_m", {})),
            "relocation_detected": False,
            "loaded_from_disk": False,
            "saved_path": saved_path_str,
            "rms_px": frozen.rms_px,
            "servo_rms_deg": servo_rms,
            "error": None,
        }
        return dict(self._map_scan_status)

    def _recording_snapshot(self) -> dict:
        with self._lock:
            rec = self._recorder
            target_fps = self._record_target_fps
            last_dir = self._last_session_dir
            last_summary = self._last_record_summary
        if rec is not None:
            snap = rec.snapshot()
            snap["last_session_dir"] = last_dir
            return snap
        return {
            "active": False,
            "session_id": last_summary["session_id"] if last_summary else None,
            "session_dir": None,
            "frames_saved": last_summary["frames_saved"] if last_summary else 0,
            "frames_detected": last_summary["frames_detected"] if last_summary else 0,
            "dropped": last_summary["dropped"] if last_summary else 0,
            "target_fps": target_fps,
            "last_session_dir": last_dir,
            "error": last_summary.get("error") if last_summary else None,
        }

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="camera-yolo-worker", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        self._tracker.stop()
        self._publisher.stop()
        with self._lock:
            rec = self._recorder
            self._recorder = None
        if rec is not None:
            summary = rec.stop()
            with self._lock:
                self._last_session_dir = summary["session_dir"]
                self._last_record_summary = summary
        with self._frame_ready:
            self._frame_ready.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None

    def _request_model_load(self, key: str) -> None:
        if key == "none":
            with self._lock:
                self._model_load_gen += 1
                self._model_loading = False
                self._status["model_loading"] = False
                self._pending_loaded_bundle = ("none", None, None, 480, None)
            return
        if key == "pink-rule":
            with self._lock:
                self._model_load_gen += 1
                self._model_loading = False
                self._status["model_loading"] = False
                self._pending_loaded_bundle = ("pink-rule", PinkDetector(), None, 540, None)
            return

        with self._lock:
            self._model_load_gen += 1
            gen = self._model_load_gen
            self._model_loading = True
            self._status["model_loading"] = True
            self._pending_loaded_bundle = None

        def _load() -> None:
            try:
                model, class_ids, imgsz = self._get_model_bundle(key)
                err = None
            except Exception as exc:
                model, class_ids, imgsz = None, None, 480
                err = f"모델 로드 실패: {exc}"
            with self._lock:
                if gen != self._model_load_gen or self._stop_event.is_set():
                    return
                self._model_loading = False
                self._status["model_loading"] = False
                self._pending_loaded_bundle = (key, model, class_ids, imgsz, err)

        threading.Thread(target=_load, name=f"yolo-load-{key}", daemon=True).start()

    def _get_model_bundle(self, key: str) -> tuple[object | None, list[int] | None, int]:
        spec = _catalog_entry(key)
        imgsz = self._imgsz_override if self._imgsz_override is not None else spec.imgsz
        if spec.loader == "pink":
            return PinkDetector(), None, imgsz
        if spec.path is None or spec.loader == "none":
            return None, None, imgsz
        resolved = str(spec.path.resolve())
        cache_key = (spec.loader, resolved, spec.prompts)
        if spec.loader == "rescue-ncnn":
            if cache_key not in self._loaded_models:
                det_model = YoloDetector(spec.path)
                det_model.predict(np.zeros((480, 640, 3), dtype=np.uint8), confidence=self._conf)
                self._loaded_models[cache_key] = det_model
            return self._loaded_models[cache_key], None, imgsz
        if cache_key not in self._loaded_models:
            from ultralytics import YOLO, YOLOE, YOLOWorld

            if spec.loader == "yoloe":
                from ultralytics.nn.text_model import MobileCLIPTS

                model = YOLOE(resolved)
                prompts = list(spec.prompts or ())
                clip_cache = Path.home() / ".cache" / "ultralytics" / "mobileclip_blt.ts"
                if clip_cache.is_file():
                    device = next(model.model.parameters()).device
                    model.model.clip_model = MobileCLIPTS(device, weight=str(clip_cache))
                    pe = model.model.get_text_pe(prompts, cache_clip_model=True)
                    model.set_classes(prompts, pe)
                else:
                    model.set_classes(prompts, model.get_text_pe(prompts))
            elif spec.loader == "world":
                model = YOLOWorld(resolved)
                model.set_classes(list(spec.prompts or ()))
            elif spec.loader == "yolo":
                model = YOLO(resolved)
            else:
                raise ValueError(f"unsupported loader {spec.loader!r}")
            dummy = np.zeros((480, 640, 3), dtype=np.uint8)
            model.predict(dummy, imgsz=imgsz, conf=self._conf, device="cpu", verbose=False)
            self._loaded_models[cache_key] = model
        model = self._loaded_models[cache_key]
        class_ids: list[int] | None = None
        if spec.class_filter is not None:
            wanted = {name.casefold() for name in spec.class_filter}
            class_ids = [idx for idx, name in model.names.items() if str(name).casefold() in wanted]
            if not class_ids:
                raise ValueError(f"filtered classes {spec.class_filter!r} absent from {spec.path.name}")
        return model, class_ids, imgsz

    def _open_capture(self, index: int | str) -> tuple[cv2.VideoCapture | None, int, str | None]:
        cams = discover_cameras()
        self._available_cameras = cams
        usb_ids = [int(cam["id"]) for cam in cams if cam["kind"] == "usb"]
        all_ids = [int(cam["id"]) for cam in cams]
        if str(index) in ("auto", "usb"):
            candidates = list(dict.fromkeys([*usb_ids, *all_ids, 0]))
        else:
            req = int(index)
            candidates = list(dict.fromkeys([req, *usb_ids, *all_ids, 0]))

        for idx in candidates:
            cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                cap = cv2.VideoCapture(idx)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                cap.set(cv2.CAP_PROP_FPS, 30)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                for _ in range(5):
                    cap.read()
                ok, frame = cap.read()
                if ok and frame is not None:
                    fourcc = _fourcc_str(cap)
                    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                    fps = cap.get(cv2.CAP_PROP_FPS)
                    print(
                        f"Opened camera #{idx}: {w}x{h} fourcc={fourcc!r} fps={fps}",
                        file=sys.stderr,
                        flush=True,
                    )
                    return cap, idx, None
            cap.release()
        return None, candidates[0] if candidates else 0, f"카메라({index})를 열 수 없습니다."

    def update_config(
        self,
        *,
        model: str | None = None,
        camera: int | None = None,
        conf: float | None = None,
        recalibrate: bool = False,
        track_enabled: bool | None = None,
        patrol_enabled: bool | None = None,
        patrol_dwell_s: float | None = None,
        reset_world_map: bool = False,
        start_map_scan: bool = False,
        freeze_map: bool = False,
        unfreeze_map: bool = False,
        track_tag: int | None = None,
        invert_pan: bool | None = None,
        invert_tilt: bool | None = None,
        swap_axes: bool | None = None,
        speed: str | None = None,
        nudge_pan: float | None = None,
        nudge_tilt: float | None = None,
        recenter: bool = False,
        calibration_locked: bool | None = None,
        record_enabled: bool | None = None,
        record_fps: float | None = None,
        record_name: str | None = None,
        rotate_deg: int | None = None,
    ) -> dict:
        valid_keys = {entry["key"] for entry in self._models}
        hold_only_arg: bool | None = None
        scan_once_arg: bool | None = None
        if reset_world_map:
            self._world_map.reset()
            with self._lock:
                self._status["world_map"] = self._world_map.snapshot()
        if start_map_scan:
            unfreeze_map = True
            scan_once_arg = True
            patrol_dwell_s = patrol_dwell_s if patrol_dwell_s is not None else 0.75
        if unfreeze_map:
            self._world_map.unfreeze_static_map()
            if self._vision is not None and self._thread is None:
                self._vision.unfreeze_map()
            with self._lock:
                self._frozen_map = None
                self._reloc_mismatch_streak = 0
                self._pending_expansion_frames.clear()
                self._pending_expansion_last_t.clear()
                self._pending_unfreeze_map = True
                self._pending_reset_builder = True
                if start_map_scan:
                    self._map_scan_status = {
                        "state": "scanning",
                        "frame_count": 0,
                        "covisible_frames": 0,
                        "seen_tag_ids": [],
                        "co_visible_edges": [],
                        "isolated_registered_ids": [],
                        "pair_distances_m": {},
                        "live_pair_distances_m": {},
                        "relocation_detected": False,
                        "loaded_from_disk": False,
                        "saved_path": None,
                        "rms_px": None,
                        "servo_rms_deg": None,
                        "error": None,
                    }
        if freeze_map:
            with self._lock:
                self._pending_freeze_map = True
        if calibration_locked is not None and not isinstance(calibration_locked, bool):
            raise ValueError("calibration_locked must be a boolean")
        if record_enabled is not None and not isinstance(record_enabled, bool):
            raise ValueError("record_enabled must be a boolean")
        if record_fps is not None:
            if (
                isinstance(record_fps, bool)
                or not isinstance(record_fps, (int, float))
                or not math.isfinite(record_fps)
                or (float(record_fps) != 0.0 and not 0.5 <= float(record_fps) <= 60.0)
            ):
                raise ValueError("record_fps must be 0 or between 0.5 and 60")
        if record_name is not None and not isinstance(record_name, str):
            raise ValueError("record_name must be a string")
        track_snap = self._tracker.snapshot()
        servo_pan = float(track_snap["pan_deg"]) if track_snap.get("pan_deg") is not None else None
        servo_tilt = float(track_snap["tilt_deg"]) if track_snap.get("tilt_deg") is not None else None
        rec_to_stop: VisionSessionRecorder | None = None
        active_rec_for_fps: VisionSessionRecorder | None = None
        with self._lock:
            if model is not None:
                if not isinstance(model, str) or model not in valid_keys:
                    raise ValueError(f"unsupported model {model!r}")
                self._pending_model = model
            if camera is not None:
                if isinstance(camera, bool) or not isinstance(camera, int) or not 0 <= camera <= 9:
                    raise ValueError("camera must be an integer between 0 and 9")
                self._pending_camera = camera
            if conf is not None:
                if (
                    isinstance(conf, bool)
                    or not isinstance(conf, (int, float))
                    or not math.isfinite(conf)
                    or not 0.05 <= float(conf) <= 0.95
                ):
                    raise ValueError("conf must be between 0.05 and 0.95")
                self._pending_conf = float(conf)
            if rotate_deg is not None:
                if isinstance(rotate_deg, bool) or not isinstance(rotate_deg, int) or rotate_deg not in (0, 90, 180, 270):
                    raise ValueError("rotate_deg must be one of 0, 90, 180, 270")
                self._pending_rotate = int(rotate_deg)
                self._force_recalibrate = True
            if recalibrate:
                self._force_recalibrate = True
            if calibration_locked is not None:
                self._calibration_locked = calibration_locked
                if self._vision is not None:
                    self._vision.set_calibration_locked(
                        calibration_locked,
                        servo_pan_deg=servo_pan,
                        servo_tilt_deg=servo_tilt,
                    )
                if "locked" in self._status.get("calibration", {}):
                    self._status["calibration"]["locked"] = calibration_locked
                if not calibration_locked and track_snap.get("hold_only"):
                    hold_only_arg = False

            if record_fps is not None:
                self._record_target_fps = None if float(record_fps) == 0.0 else float(record_fps)
                active_rec_for_fps = self._recorder

            if record_enabled is True:
                if self._recorder is None:
                    res = self._status.get("resolution") or [640, 480]
                    res_w = int(res[0]) if res[0] > 0 else 640
                    res_h = int(res[1]) if res[1] > 0 else 480
                    self._recorder = VisionSessionRecorder(
                        self._sessions_dir,
                        width=res_w,
                        height=res_h,
                        detector=self._model_key,
                        camera=self._camera,
                        target_fps=self._record_target_fps,
                        session_name=record_name,
                    )
            elif record_enabled is False and self._recorder is not None:
                rec_to_stop = self._recorder
                self._recorder = None

            pending_model = self._pending_model if self._pending_model is not None else self._model_key
            pending_cam = self._pending_camera if self._pending_camera is not None else self._camera
            pending_conf = self._pending_conf if self._pending_conf is not None else self._conf
            pending_rotate = self._pending_rotate if self._pending_rotate is not None else self._rotate_deg
            cal_locked_state = self._calibration_locked

        if active_rec_for_fps is not None:
            active_rec_for_fps.set_target_fps(self._record_target_fps)
        if rec_to_stop is not None:
            summary = rec_to_stop.stop()
            with self._lock:
                self._last_session_dir = summary["session_dir"]
                self._last_record_summary = summary
        rec_snap = self._recording_snapshot()
        with self._lock:
            self._status["recording"] = rec_snap

        tracking = self._tracker.configure(
            enabled=track_enabled,
            patrol_enabled=patrol_enabled,
            scan_once=scan_once_arg,
            patrol_dwell_s=patrol_dwell_s,
            hold_only=hold_only_arg,
            target_id=track_tag,
            invert_pan=invert_pan,
            invert_tilt=invert_tilt,
            swap_axes=swap_axes,
            speed=speed,
            nudge_pan=nudge_pan,
            nudge_tilt=nudge_tilt,
            recenter=recenter,
        )
        world_map_snap = self._world_map.snapshot()
        with self._lock:
            map_scan_snap = dict(self._map_scan_status)
        return {
            "model": pending_model,
            "camera": pending_cam,
            "conf": pending_conf,
            "rotate_deg": pending_rotate,
            "recalibrate": bool(recalibrate),
            "calibration_locked": cal_locked_state,
            "tracking": tracking,
            "world_map": world_map_snap,
            "map_scan": map_scan_snap,
            "recording": rec_snap,
        }

    def is_alive(self) -> bool:
        t = self._thread
        return t is not None and t.is_alive() and not self._stop_event.is_set()

    def status_snapshot(self) -> dict:
        with self._lock:
            return dict(self._status)

    def wait_frame(self, last_seq: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
        with self._frame_ready:
            if self._frame_seq == last_seq and self.is_alive():
                self._frame_ready.wait(timeout=timeout)
            return self._frame_seq, self._latest_jpeg

    def _run(self) -> None:
        detector = build_detector(self._family)
        active_model_key = self._model_key
        active_conf = self._conf
        active_rotate_deg = self._rotate_deg
        active_model: object | None = None
        active_class_ids: list[int] | None = None
        active_imgsz = 480
        model_err: str | None = None

        cap, active_camera, open_err = self._open_capture(self._camera_spec)
        active_is_usb = any(cam["id"] == active_camera and cam["kind"] == "usb" for cam in self._available_cameras)
        self._request_model_load(active_model_key)
        with self._lock:
            self._camera = active_camera
            self._status["camera"] = active_camera
            self._status["available_cameras"] = self._available_cameras
            self._status["running"] = cap is not None
            self._status["error"] = open_err or model_err

        fps_smooth = 0.0
        read_failures = 0
        last_rescan = time.monotonic()
        frame_idx = 0
        cached_detections: list[dict[str, object]] = []
        cached_boxes: list[tuple[int, int, int, int, str]] = []
        last_result = None
        pink_box: tuple[int, int, int, int] | None = None
        try:
            while not self._stop_event.is_set():
                with self._lock:
                    req_cam = self._pending_camera
                    self._pending_camera = None
                    req_model = self._pending_model
                    self._pending_model = None
                    req_conf = self._pending_conf
                    self._pending_conf = None
                    req_rotate = self._pending_rotate
                    self._pending_rotate = None
                    loaded_bundle = self._pending_loaded_bundle
                    if loaded_bundle is not None:
                        self._pending_loaded_bundle = None
                    is_model_loading = self._model_loading

                if loaded_bundle is not None:
                    b_key, b_model, b_cids, b_imgsz, b_err = loaded_bundle
                    if b_key == active_model_key:
                        active_model = b_model
                        active_class_ids = b_cids
                        active_imgsz = b_imgsz
                        model_err = b_err
                        frame_idx = 0

                if req_conf is not None:
                    active_conf = req_conf
                if req_rotate is not None:
                    active_rotate_deg = req_rotate
                if req_model is not None and req_model != active_model_key:
                    active_model_key = req_model
                    active_model = None
                    last_result = None
                    pink_box = None
                    cached_detections = []
                    cached_boxes = []
                    model_err = None
                    self._request_model_load(req_model)
                    with self._lock:
                        is_model_loading = self._model_loading

                if req_cam is not None and req_cam != active_camera:
                    if cap is not None:
                        cap.release()
                    cap, active_camera, cam_err = self._open_capture(req_cam)
                    active_is_usb = any(cam["id"] == active_camera and cam["kind"] == "usb" for cam in self._available_cameras)
                    read_failures = 0
                    with self._lock:
                        self._camera = active_camera
                        self._status["camera"] = active_camera
                        self._status["available_cameras"] = self._available_cameras
                        self._status["running"] = cap is not None
                        self._status["error"] = cam_err

                if cap is None:
                    if time.monotonic() - last_rescan >= 2.0:
                        last_rescan = time.monotonic()
                        cap, active_camera, cam_err = self._open_capture("auto" if active_is_usb or str(self._camera_spec) in ("auto", "usb") else active_camera)
                        active_is_usb = any(cam["id"] == active_camera and cam["kind"] == "usb" for cam in self._available_cameras)
                        with self._lock:
                            self._camera = active_camera
                            self._status["camera"] = active_camera
                            self._status["available_cameras"] = self._available_cameras
                            self._status["running"] = cap is not None
                            self._status["error"] = cam_err
                    time.sleep(0.25)
                    continue

                t0 = time.monotonic()
                ok, raw_frame, read_err = _safe_read_frame(cap)
                if not ok or raw_frame is None:
                    read_failures += 1
                    with self._lock:
                        self._status["error"] = read_err or f"카메라(#{active_camera}) 프레임 읽기 실패 ({read_failures})"
                    if read_failures >= 5:
                        print(
                            f"Camera #{active_camera} read failed 5 times; reconnecting...",
                            file=sys.stderr,
                            flush=True,
                        )
                        cap.release()
                        cap = None
                        read_failures = 0
                        last_rescan = 0.0
                    time.sleep(0.1)
                    continue
                read_failures = 0
                try:
                    raw_h, raw_w = raw_frame.shape[:2]
                    frame = _rotate_frame(raw_frame, active_rotate_deg)

                    vis = frame.copy()
                    if isinstance(active_model, PinkDetector):
                        last_result = None
                        cached_boxes = []
                        pink_box = active_model.detect(frame)
                        if pink_box is not None:
                            draw_box(vis, pink_box)
                            x1, y1, x2, y2 = pink_box
                            cv2.putText(
                                vis,
                                "victim (pink)",
                                (x1, max(16, y1 - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.55,
                                (80, 245, 95),
                                2,
                                cv2.LINE_AA,
                            )
                            cv2.circle(vis, (int(round((x1 + x2) / 2.0)), int(y2)), 5, (0, 235, 255), -1, cv2.LINE_AA)
                            cached_detections = [{"label": "victim_pink", "conf": 1.0}]
                        else:
                            cached_detections = []
                    elif isinstance(active_model, YoloDetector):
                        last_result = None
                        cached_boxes = []
                        det = active_model.predict(frame, confidence=active_conf)
                        if det is not None:
                            pink_box = det.box
                            draw_box(vis, pink_box)
                            x1, y1, x2, y2 = pink_box
                            cv2.putText(
                                vis,
                                f"rescue {det.confidence:.2f}",
                                (x1, max(16, y1 - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.55,
                                (80, 245, 95),
                                2,
                                cv2.LINE_AA,
                            )
                            cv2.circle(vis, (int(round((x1 + x2) / 2.0)), int(y2)), 5, (0, 235, 255), -1, cv2.LINE_AA)
                            cached_detections = [{"label": "rescue_target", "conf": round(float(det.confidence), 3)}]
                        else:
                            pink_box = None
                            cached_detections = []
                    elif active_model is not None:
                        pink_box = None
                        if frame_idx % 3 == 0:
                            result = active_model.predict(
                                frame,
                                imgsz=active_imgsz,
                                conf=active_conf,
                                classes=active_class_ids,
                                device="cpu",
                                verbose=False,
                            )[0]
                            last_result = result
                            vis = result.plot(img=vis)
                            cached_detections = []
                            cached_boxes = []
                            if result.boxes is not None and len(result.boxes):
                                names = result.names
                                confs = result.boxes.conf.tolist()
                                classes = result.boxes.cls.tolist()
                                xyxys = result.boxes.xyxy.tolist()
                                for idx_box in sorted(range(len(confs)), key=confs.__getitem__, reverse=True)[:20]:
                                    lbl = str(names.get(int(classes[idx_box]), int(classes[idx_box])))
                                    score = round(float(confs[idx_box]), 3)
                                    cached_detections.append({"label": lbl, "conf": score})
                                    x1, y1, x2, y2 = (int(round(v)) for v in xyxys[idx_box])
                                    cached_boxes.append((x1, y1, x2, y2, f"{lbl} {score:.2f}"))
                        else:
                            for x1, y1, x2, y2, tag_txt in cached_boxes:
                                cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 160, 40), 2)
                                cv2.putText(vis, tag_txt, (x1, max(16, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 160, 40), 2, cv2.LINE_AA)
                    else:
                        last_result = None
                        pink_box = None
                        cached_detections = []
                        cached_boxes = []
                    detections = cached_detections
                    frame_idx += 1

                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    corners, ids, _ = detector.detectMarkers(gray)
                    detected_ids = annotate_tags(vis, corners, ids)

                    h, w = frame.shape[:2]
                    track_snap_pre = self._tracker.snapshot()
                    servo_pan_pre = (
                        float(track_snap_pre["pan_deg"])
                        if track_snap_pre.get("pan_deg") is not None
                        else None
                    )
                    servo_tilt_pre = (
                        float(track_snap_pre["tilt_deg"])
                        if track_snap_pre.get("tilt_deg") is not None
                        else None
                    )
                    if self._vision is None or self._vision_size != (w, h):
                        scaled = scale_calibration(self._base_calibration, (w, h))
                        self._vision = BoatVision(scaled, recalibrate_interval_s=self._recal_interval_s)
                        self._vision.set_calibration_locked(
                            self._calibration_locked,
                            servo_pan_deg=servo_pan_pre,
                            servo_tilt_deg=servo_tilt_pre,
                        )
                        self._vision_size = (w, h)
                        self._world_map.unfreeze_static_map()
                        self._bucket_last_added.clear()
                        self._map_builder = StaticMapBuilder(
                            scaled.camera_matrix,
                            scaled.dist_coeffs,
                            fixed_tag_size_m=self._fixed_tag_size_m,
                            water_z_m=scaled.water_z_m,
                            floor_z_m=self._floor_z_m,
                            expected_tag_ids=tuple(sorted(scaled.world_tags.keys())),
                            tank_radius_m=0.60,
                        )
                        self._frozen_map = None
                        self._reloc_mismatch_streak = 0
                        self._pending_expansion_frames.clear()
                        self._pending_expansion_last_t.clear()
                        self._last_cal_count = int(self._vision.calibration_count)
                        if self._autoload_frozen_map and self._frozen_map_path is not None:
                            loaded = load_frozen_map(self._frozen_map_path)
                            if loaded is not None and loaded.frame_size_px in (None, (w, h)):
                                self._vision.apply_frozen_map(loaded)
                                self._world_map.set_frozen_static_map(loaded)
                                self._frozen_map = loaded
                                self._last_cal_count = int(self._vision.calibration_count)
                                servo_rms_d = loaded.servo_kinematics.rms_deg if loaded.servo_kinematics is not None else None
                                self._map_scan_status = {
                                    "state": "frozen",
                                    "frame_count": loaded.frame_count,
                                    "covisible_frames": len(loaded.co_visible_edges),
                                    "seen_tag_ids": list(loaded.mapped_ids),
                                    "co_visible_edges": [list(e) for e in loaded.co_visible_edges],
                                    "isolated_registered_ids": list(loaded.isolated_registered_ids),
                                    "pair_distances_m": loaded.pair_distances_m(),
                                    "live_pair_distances_m": {},
                                    "relocation_detected": False,
                                    "loaded_from_disk": True,
                                    "saved_path": self._frozen_map_path.name,
                                    "rms_px": loaded.rms_px,
                                    "servo_rms_deg": servo_rms_d,
                                    "error": None,
                                }
                    tag_corners: dict[int, np.ndarray] = {}
                    if ids is not None:
                        seen_tags: set[int] = set()
                        for marker_id, observed in zip(ids.flatten(), corners):
                            mid = int(marker_id)
                            if mid in seen_tags:
                                tag_corners.pop(mid, None)
                                continue
                            seen_tags.add(mid)
                            tag_corners[mid] = observed.reshape(4, 2)
                    with self._lock:
                        force_recal = self._force_recalibrate
                        self._force_recalibrate = False
                        cal_locked = self._calibration_locked
                        req_freeze = self._pending_freeze_map
                        self._pending_freeze_map = False
                        req_unfreeze = self._pending_unfreeze_map
                        self._pending_unfreeze_map = False
                        req_reset_builder = self._pending_reset_builder
                        self._pending_reset_builder = False

                    if req_reset_builder and self._map_builder is not None:
                        self._map_builder.reset()
                        self._bucket_last_added.clear()
                    if req_unfreeze:
                        self._vision.unfreeze_map()
                        self._world_map.unfreeze_static_map()
                        self._frozen_map = None
                        self._reloc_mismatch_streak = 0
                        self._pending_expansion_frames.clear()
                        self._pending_expansion_last_t.clear()
                        self._last_cal_count = int(self._vision.calibration_count)
                        if not track_snap_pre.get("scan_once_enabled"):
                            self._map_scan_status = {
                                **self._map_scan_status,
                                "state": "idle",
                                "pair_distances_m": {},
                                "live_pair_distances_m": {},
                                "relocation_detected": False,
                                "loaded_from_disk": False,
                                "rms_px": None,
                                "servo_rms_deg": None,
                                "error": None,
                            }

                    target_px = _extract_target_pixel(last_result, tag_corners, rule_box=pink_box, frame_size=(w, h))
                    servo_moving = (
                        abs(float(track_snap_pre.get("vel_pan_dps", 0.0))) > 2.5
                        or abs(float(track_snap_pre.get("vel_tilt_dps", 0.0))) > 2.5
                    )
                    expected_anchor_ids = self._vision._initial_calibration.world_tags.keys()
                    visible_all_anchors = sorted(expected_anchor_ids & tag_corners.keys())
                    visible_anchor_ids = sorted(self._vision.calibration.world_tags.keys() & tag_corners.keys())

                    if (
                        len(visible_all_anchors) >= 2
                        and bool(track_snap_pre.get("settled", True))
                        and not servo_moving
                    ):
                        _, live_pairs = measure_covisible_pairs(
                            self._vision.calibration.camera_matrix,
                            self._vision.calibration.dist_coeffs,
                            tag_corners,
                            self._fixed_tag_size_m,
                            ids=visible_all_anchors,
                        )
                        if live_pairs:
                            self._map_scan_status["live_pair_distances_m"] = {
                                f"{i}-{j}": round(pm.dist_m, 4) for (i, j), pm in sorted(live_pairs.items())
                            }
                        if self._vision._map_frozen and self._frozen_map is not None and live_pairs:
                            dist_ok, max_err_m, pair_diffs = check_frozen_map_distance_consistency(
                                self._frozen_map.world_tags,
                                live_pairs,
                                tol_m=0.055,
                            )
                            if pair_diffs:
                                if not dist_ok:
                                    self._reloc_mismatch_streak += 1
                                    self._reloc_last_err_m = max_err_m
                                    if self._reloc_mismatch_streak >= 3:
                                        self._vision.unfreeze_map()
                                        self._world_map.unfreeze_static_map()
                                        self._frozen_map = None
                                        self._reloc_mismatch_streak = 0
                                        self._pending_expansion_frames.clear()
                                        self._pending_expansion_last_t.clear()
                                        self._last_cal_count = int(self._vision.calibration_count)
                                        if self._map_builder is not None:
                                            self._map_builder.reset()
                                        self._bucket_last_added.clear()
                                        if self._frozen_map_path is not None:
                                            try:
                                                self._frozen_map_path.unlink(missing_ok=True)
                                            except OSError:
                                                pass
                                        self._map_scan_status = {
                                            **self._map_scan_status,
                                            "state": "collecting",
                                            "relocation_detected": True,
                                            "loaded_from_disk": False,
                                            "saved_path": None,
                                            "pair_distances_m": {},
                                            "rms_px": None,
                                            "servo_rms_deg": None,
                                            "error": f"태그 배치 변경 감지 (거리 차 {max_err_m * 100:.1f}cm) — 새 실측 거리로 재정합 중",
                                        }
                                        visible_anchor_ids = sorted(self._vision.calibration.world_tags.keys() & tag_corners.keys())
                                else:
                                    self._reloc_mismatch_streak = 0

                        if self._vision._map_frozen and self._frozen_map is not None and self._reloc_mismatch_streak == 0:
                            unmapped_vis = [tid for tid in visible_all_anchors if tid not in self._frozen_map.world_tags]
                            mapped_vis = [tid for tid in visible_all_anchors if tid in self._frozen_map.world_tags]
                            if unmapped_vis and mapped_vis:
                                pan_use = float(servo_pan_pre if servo_pan_pre is not None else 90.0)
                                tilt_use = float(servo_tilt_pre if servo_tilt_pre is not None else 90.0)
                                for new_tid in unmapped_vis:
                                    if (t0 - self._pending_expansion_last_t.get(new_tid, -1e9)) < 0.15:
                                        continue
                                    self._pending_expansion_last_t[new_tid] = t0
                                    buf = self._pending_expansion_frames.setdefault(new_tid, [])
                                    buf.append(
                                        ScanFrame(
                                            pan_deg=pan_use,
                                            tilt_deg=tilt_use,
                                            tag_corners=dict(tag_corners),
                                            target_px=target_px,
                                            timestamp_s=t0,
                                        )
                                    )
                                    if len(buf) > 8:
                                        del buf[0]
                                    if len(buf) >= 3 and self._frozen_map is not None:
                                        expanded = expand_frozen_map_with_covisible_tag(
                                            self._frozen_map,
                                            new_tid,
                                            buf,
                                            self._vision.calibration.camera_matrix,
                                            self._vision.calibration.dist_coeffs,
                                            fixed_tag_size_m=self._fixed_tag_size_m,
                                            floor_z_m=self._floor_z_m,
                                            tank_radius_m=0.60,
                                        )
                                        if expanded is not None:
                                            self._frozen_map = expanded
                                            self._vision.apply_frozen_map(expanded)
                                            self._world_map.set_frozen_static_map(expanded)
                                            self._last_cal_count = int(self._vision.calibration_count)
                                            saved_name = self._map_scan_status.get("saved_path")
                                            if self._frozen_map_path is not None:
                                                try:
                                                    save_frozen_map(self._frozen_map_path, expanded)
                                                    saved_name = self._frozen_map_path.name
                                                except OSError:
                                                    pass
                                            self._map_scan_status = {
                                                **self._map_scan_status,
                                                "seen_tag_ids": expanded.mapped_ids,
                                                "co_visible_edges": [list(e) for e in expanded.co_visible_edges],
                                                "isolated_registered_ids": list(expanded.isolated_registered_ids),
                                                "pair_distances_m": expanded.pair_distances_m(),
                                                "saved_path": saved_name,
                                                "error": None,
                                            }
                                            self._pending_expansion_frames.pop(new_tid, None)
                                            visible_anchor_ids = sorted(self._vision.calibration.world_tags.keys() & tag_corners.keys())

                    is_sweeping = bool(track_snap_pre.get("scan_once_enabled")) or bool(track_snap_pre.get("patrol_enabled"))
                    can_collect_angles = is_sweeping or (len(visible_all_anchors) >= 2) or (servo_pan_pre is not None and servo_tilt_pre is not None)
                    if (
                        self._map_builder is not None
                        and not self._vision._map_frozen
                        and bool(track_snap_pre.get("settled", True))
                        and not servo_moving
                        and can_collect_angles
                        and visible_all_anchors
                    ):
                        eff_pan = float(servo_pan_pre if servo_pan_pre is not None else 90.0)
                        eff_tilt = float(servo_tilt_pre if servo_tilt_pre is not None else 90.0)
                        bucket_key = (
                            round(eff_pan / 3.0),
                            round(eff_tilt / 3.0),
                            tuple(visible_all_anchors),
                        )
                        last_b_t, last_b_cnt = self._bucket_last_added.get(bucket_key, (-1e9, 0))
                        should_add = is_sweeping or ((t0 - last_b_t) >= 0.45 and last_b_cnt < 5)
                        if should_add:
                            if self._map_builder.add_frame(
                                ScanFrame(
                                    pan_deg=eff_pan,
                                    tilt_deg=eff_tilt,
                                    tag_corners=tag_corners,
                                    target_px=target_px,
                                    timestamp_s=t0,
                                )
                            ):
                                self._bucket_last_added[bucket_key] = (t0, last_b_cnt + 1)
                                prog = self._map_builder.progress()
                                self._map_scan_status = {
                                    **self._map_scan_status,
                                    "state": "scanning" if track_snap_pre.get("scan_once_enabled") else "collecting",
                                    **prog,
                                }
                                if (
                                    not track_snap_pre.get("scan_once_enabled")
                                    and (t0 - self._last_autofreeze_try_s) >= 2.0
                                    and (
                                        (int(prog["covisible_frames"]) >= 4 and len(prog["seen_tag_ids"]) >= 3)
                                        or (int(prog["covisible_frames"]) >= 5 and len(prog["seen_tag_ids"]) >= 2)
                                    )
                                ):
                                    self._last_autofreeze_try_s = t0
                                    self._build_and_freeze_map_locked()
                                    visible_anchor_ids = sorted(self._vision.calibration.world_tags.keys() & tag_corners.keys())

                    scan_seq_now = int(track_snap_pre.get("scan_completed_seq", 0))
                    scan_just_completed = scan_seq_now > self._last_scan_completed_seq
                    if scan_just_completed:
                        self._last_scan_completed_seq = scan_seq_now
                    if scan_just_completed or req_freeze:
                        self._build_and_freeze_map_locked()
                        visible_anchor_ids = sorted(self._vision.calibration.world_tags.keys() & tag_corners.keys())

                    servo_delta_deg = 0.0
                    if self._last_cal_servo is not None and servo_pan_pre is not None and servo_tilt_pre is not None:
                        servo_delta_deg = max(
                            abs(servo_pan_pre - self._last_cal_servo[0]),
                            abs(servo_tilt_pre - self._last_cal_servo[1]),
                        )
                    refresh_rot = bool(
                        visible_anchor_ids
                        and (bool(track_snap_pre.get("patrol_enabled")) or servo_delta_deg >= 0.5)
                    )
                    if (
                        cal_locked
                        and not force_recal
                        and servo_pan_pre is not None
                        and servo_tilt_pre is not None
                    ):
                        self._vision.update_locked_servo_angles(servo_pan_pre, servo_tilt_pre)
                    prev_cal_count = self._last_cal_count
                    vision_est = self._vision.estimate_frame(
                        tag_corners,
                        target_px,
                        now_s=t0,
                        force_recalibrate=force_recal,
                        refresh_rotation=refresh_rot,
                        servo_pan_deg=servo_pan_pre,
                        servo_tilt_deg=servo_tilt_pre,
                    )
                    if (
                        cal_locked
                        and force_recal
                        and servo_pan_pre is not None
                        and servo_tilt_pre is not None
                    ):
                        self._vision.update_locked_servo_angles(servo_pan_pre, servo_tilt_pre)
                    cal_info = vision_est["calibration"]
                    cal_updated_this_frame = int(cal_info["count"]) != prev_cal_count
                    if cal_updated_this_frame:
                        self._last_cal_count = int(cal_info["count"])
                        if servo_pan_pre is not None and servo_tilt_pre is not None:
                            self._last_cal_servo = (servo_pan_pre, servo_tilt_pre)
                    projection_valid = compute_projection_valid(
                        cal_info,
                        visible_anchor_ids=visible_anchor_ids,
                        cal_updated_this_frame=cal_updated_this_frame,
                        servo_delta_deg=servo_delta_deg,
                        servo_moving=servo_moving,
                        cal_locked=cal_locked,
                    )
                    cam_pose = cal_info.get("camera_pose")
                    boat_pose = vision_est["boat"]
                    target_pose = vision_est["target"]
                    target_conf = float(detections[0]["conf"]) if detections else (1.0 if target_px is not None else None)
                    world_map_snap = self._world_map.update(
                        t0,
                        visible_anchors=visible_anchor_ids,
                        boat_obs=boat_pose,
                        target_obs=target_pose,
                        target_conf=target_conf,
                        projection_valid=projection_valid,
                    )
                    wm_target = world_map_snap.get("target")
                    if projection_valid and target_pose is not None:
                        publish_target = target_pose
                    elif self._vision._map_frozen and isinstance(wm_target, dict):
                        publish_target = {"x_m": float(wm_target["x_m"]), "y_m": float(wm_target["y_m"])}
                    else:
                        publish_target = None
                    if cal_info["calibrated"]:
                        self._publisher.publish(
                            t0,
                            boat_pose if projection_valid else None,
                            publish_target,
                        )

                    with self._lock:
                        active_rec = self._recorder
                    if active_rec is not None:
                        record_box: tuple[int, int, int, int] | None = None
                        ignored_inside_tag = False
                        if isinstance(active_model, (PinkDetector, YoloDetector)):
                            record_box = pink_box
                            ignored_inside_tag = bool(pink_box is not None and target_px is None)
                        elif last_result is not None and last_result.boxes is not None and len(last_result.boxes):
                            confs = last_result.boxes.conf.tolist()
                            best_i = max(range(len(confs)), key=confs.__getitem__)
                            xyxy = last_result.boxes.xyxy.tolist()[best_i]
                            record_box = tuple(int(round(v)) for v in xyxy)
                            ignored_inside_tag = bool(target_px is None)
                        active_rec.record_frame(
                            frame,
                            detector=active_model_key,
                            bbox_xyxy=record_box,
                            water_contact_px=target_px,
                            ignored_inside_tag=ignored_inside_tag,
                            target_world_xy_m=(
                                (target_pose["x_m"], target_pose["y_m"]) if target_pose is not None else None
                            ),
                            boat_pose=boat_pose,
                            tags=detected_ids,
                            t_mono_s=t0,
                        )
                    rec_snap = self._recording_snapshot()

                    track_id = int(self._tracker.snapshot()["target_id"])
                    track_px: tuple[float, float] | None = None
                    if track_id in tag_corners:
                        center = tag_corners[track_id].mean(axis=0)
                        track_px = (float(center[0]), float(center[1]))
                    raw_track_px = (
                        _unrotate_point(track_px, (raw_w, raw_h), active_rotate_deg)
                        if track_px is not None
                        else None
                    )
                    self._tracker.update_observation(t0, raw_track_px, (raw_w, raw_h))
                    track_snap = self._tracker.snapshot()

                    dt = max(1e-4, time.monotonic() - t0)
                    inst_fps = 1.0 / dt
                    fps_smooth = inst_fps if fps_smooth == 0.0 else 0.8 * fps_smooth + 0.2 * inst_fps

                    border_color = {
                        "ok": (70, 200, 60),
                        "partial": (0, 175, 255),
                    }.get(cal_info.get("placement_status", "error"), (55, 55, 235))
                    cv2.rectangle(vis, (2, 2), (w - 3, h - 3), border_color, 4)

                    if track_snap["enabled"]:
                        cx, cy = w // 2, h // 2
                        db_x = max(8, int(round(w * 0.5 * 0.055)))
                        db_y = max(8, int(round(h * 0.5 * 0.055)))
                        cv2.rectangle(vis, (cx - db_x, cy - db_y), (cx + db_x, cy + db_y), (255, 220, 40), 1, cv2.LINE_AA)
                        cv2.drawMarker(vis, (cx, cy), (255, 220, 40), cv2.MARKER_CROSS, 14, 1, cv2.LINE_AA)
                        if track_px is not None:
                            tx, ty = int(round(track_px[0])), int(round(track_px[1]))
                            cv2.arrowedLine(vis, (cx, cy), (tx, ty), (0, 235, 255), 2, cv2.LINE_AA, tipLength=0.18)
                            cv2.circle(vis, (tx, ty), 7, (0, 235, 255), 2, cv2.LINE_AA)

                    tag_labels = [ROLE_LABELS.get(tid, f"ID:{tid}") for tid in detected_ids]
                    if cal_info["calibrated"] and cam_pose is not None:
                        if cal_info.get("map_frozen"):
                            cam_prefix = f"FROZEN[{cal_info.get('update_mode', 'svd')}]"
                        elif cal_info.get("locked"):
                            cam_prefix = "CAM LOCKED"
                        else:
                            cam_prefix = "CAM"
                        rms_txt = f" rms={cal_info['reproj_px']}px" if cal_info.get("reproj_px") is not None else ""
                        cal_hud = f"{cam_prefix}@({cam_pose['x_m']:+.2f},{cam_pose['y_m']:+.2f},{cam_pose['z_m']:+.2f})m{rms_txt}"
                    else:
                        cal_hud = "NO FLOOR TAGS 1..4 - MOVE CAMERA"
                    pose_hud = (
                        f"Boat ({boat_pose['x_m']:+.2f},{boat_pose['y_m']:+.2f})m {boat_pose['yaw_deg']:+.0f}deg"
                        if boat_pose is not None
                        else "Boat Tag #0 lost"
                    )
                    model_badge = f"{active_model_key} (loading)" if is_model_loading else active_model_key
                    det_label = "victim" if active_model_key in ("rescue-yolo", "pink-rule") else "white_pawn"
                    wm_boat = world_map_snap.get("boat")
                    wm_target = world_map_snap.get("target")
                    boat_tag_txt = "LIVE" if (wm_boat and wm_boat.get("observed")) else ("PRED" if wm_boat else "--")
                    tgt_tag_txt = "LIVE" if (wm_target and wm_target.get("observed")) else ("FROZEN" if (wm_target and cal_info.get("map_frozen")) else ("PRED" if wm_target else "--"))
                    hud_lines = [
                        f"CAM #{active_camera} | {model_badge} | {fps_smooth:.1f} FPS",
                        f"AprilTag 25h9: {tag_labels if tag_labels else 'none'} | {det_label}: {len(detections)}",
                        f"{cal_hud} | {pose_hud}",
                        f"MAP {len(world_map_snap.get('mapped_anchors', []))}/4 ({world_map_snap.get('coverage_pct', 0)}%) | Boat:{boat_tag_txt} Victim:{tgt_tag_txt}",
                    ]
                    if track_snap.get("scan_once_enabled"):
                        hud_lines.append(
                            f"SCAN_ONCE {track_snap.get('scan_once_progress', '0/7')} [{track_snap.get('patrol_sector', '')}] "
                            f"Pan={track_snap['pan_deg']}deg Tilt={track_snap['tilt_deg']}deg"
                        )
                    elif track_snap.get("patrol_enabled"):
                        hud_lines.append(
                            f"PATROL [{track_snap.get('patrol_sector', '')}] "
                            f"Pan={track_snap['pan_deg']}deg Tilt={track_snap['tilt_deg']}deg"
                        )
                    elif track_snap["enabled"]:
                        err_px = track_snap["error_px"]
                        err_str = f"err=({err_px[0]:+.0f},{err_px[1]:+.0f})px" if err_px else "searching"
                        hud_lines.append(
                            f"TRACK ID#{track_snap['target_id']} [{str(track_snap['state']).upper()}] "
                            f"Pan={track_snap['pan_deg']}deg Tilt={track_snap['tilt_deg']}deg | {err_str}"
                        )
                    _draw_hud(vis, hud_lines)
                    ok_enc, buf = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                    if not ok_enc:
                        continue

                    with self._frame_ready:
                        self._model_key = active_model_key
                        self._conf = active_conf
                        self._rotate_deg = active_rotate_deg
                        self._latest_jpeg = buf.tobytes()
                        self._frame_seq += 1
                        self._status = {
                            "running": True,
                            "camera": active_camera,
                            "resolution": [int(w), int(h)],
                            "fps": round(fps_smooth, 1),
                            "family": self._family,
                            "model": active_model_key,
                            "model_loading": is_model_loading,
                            "conf": round(active_conf, 2),
                            "rotate_deg": active_rotate_deg,
                            "available_models": self._models,
                            "available_cameras": self._available_cameras,
                            "tags": detected_ids,
                            "detections": detections,
                            "calibration": cal_info,
                            "camera_pose": cam_pose,
                            "boat_pose": boat_pose,
                            "target_pose": target_pose,
                            "world_map": world_map_snap,
                            "map_scan": dict(self._map_scan_status),
                            "tracking": track_snap,
                            "vision_bridge": self._publisher.snapshot(),
                            "recording": rec_snap,
                            "error": model_err,
                        }
                        self._frame_ready.notify_all()
                except Exception as exc:
                    print(f"CameraWorker frame loop error: {exc}", file=sys.stderr, flush=True)
                    with self._lock:
                        self._status["error"] = f"프레임 처리 오류: {exc}"
                    time.sleep(0.05)
        finally:
            with self._frame_ready:
                self._status["running"] = False
                self._frame_ready.notify_all()
            with self._lock:
                rec_left = self._recorder
                self._recorder = None
            if rec_left is not None:
                summary = rec_left.stop()
                with self._lock:
                    self._last_session_dir = summary["session_dir"]
                    self._last_record_summary = summary
            if cap is not None:
                cap.release()


class CameraServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, server_address: tuple[str, int], worker: CameraWorker) -> None:
        self.worker = worker
        super().__init__(server_address, CameraRequestHandler)


class CameraRequestHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def setup(self) -> None:
        super().setup()
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connection.settimeout(15.0)
        except OSError:
            pass

    def log_message(self, format: str, *args) -> None:  # noqa: A002
        return

    def _send_json(self, status: HTTPStatus, payload: dict) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        if status.value >= 400:
            self.close_connection = True
            self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == "/camera/status":
            self._send_json(HTTPStatus.OK, self.server.worker.status_snapshot())
            return
        if path == "/camera/stream":
            try:
                self.connection.settimeout(5.0)
            except OSError:
                pass
            self.close_connection = True
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last_seq = -1
            try:
                while self.server.worker.is_alive():
                    seq, jpeg = self.server.worker.wait_frame(last_seq, timeout=1.0)
                    if jpeg is None or seq == last_seq:
                        continue
                    last_seq = seq
                    part = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        + jpeg
                        + b"\r\n"
                    )
                    self.wfile.write(part)
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                return
            return
        self._send_json(HTTPStatus.NOT_FOUND, {"error": "not found"})

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path != "/camera/config":
            self._send_json(HTTPStatus.NOT_FOUND, {"error": "not found"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "invalid content-length"})
            return
        if length <= 0 or length > 8192:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "invalid body size"})
            return
        try:
            body = json.loads(self.rfile.read(length).decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "invalid JSON"})
            return
        if not isinstance(body, dict):
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "expected JSON object"})
            return
        try:
            track_enabled = body.get("track_enabled")
            track_tag = body.get("track_tag")
            invert_pan = body.get("invert_pan")
            invert_tilt = body.get("invert_tilt")
            swap_axes = body.get("swap_axes")
            nudge_pan = body.get("nudge_pan")
            nudge_tilt = body.get("nudge_tilt")
            if "recenter" in body and not isinstance(body["recenter"], bool):
                raise ValueError("recenter must be a boolean")
            if "recalibrate" in body and not isinstance(body["recalibrate"], bool):
                raise ValueError("recalibrate must be a boolean")
            if "reset_world_map" in body and not isinstance(body["reset_world_map"], bool):
                raise ValueError("reset_world_map must be a boolean")
            for bool_field in ("start_map_scan", "freeze_map", "unfreeze_map"):
                if bool_field in body and not isinstance(body[bool_field], bool):
                    raise ValueError(f"{bool_field} must be a boolean")
            updated = self.server.worker.update_config(
                model=body.get("model"),
                camera=body.get("camera"),
                conf=body.get("conf"),
                recalibrate=bool(body.get("recalibrate", False)),
                track_enabled=track_enabled,
                patrol_enabled=body.get("patrol_enabled"),
                patrol_dwell_s=body.get("patrol_dwell_s"),
                reset_world_map=bool(body.get("reset_world_map", False)),
                start_map_scan=bool(body.get("start_map_scan", False)),
                freeze_map=bool(body.get("freeze_map", False)),
                unfreeze_map=bool(body.get("unfreeze_map", False)),
                track_tag=track_tag,
                invert_pan=invert_pan,
                invert_tilt=invert_tilt,
                swap_axes=swap_axes,
                speed=body.get("speed"),
                nudge_pan=nudge_pan,
                nudge_tilt=nudge_tilt,
                recenter=bool(body.get("recenter", False)),
                calibration_locked=body.get("calibration_locked"),
                record_enabled=body.get("record_enabled"),
                record_fps=body.get("record_fps"),
                record_name=body.get("record_name"),
                rotate_deg=body.get("rotate_deg"),
            )
        except ValueError as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            return
        self._send_json(HTTPStatus.OK, updated)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="auto", help="OpenCV camera index or 'auto' for USB camera (default: auto)")
    parser.add_argument("--port", type=int, default=8795, help="loopback HTTP port (default: 8795)")
    parser.add_argument(
        "--model",
        default="rescue-yolo",
        help="initial model key (rescue-yolo, pink-rule, yoloe-pawn, world-pawn, white-pawn-v8m, none)",
    )
    parser.add_argument("--conf", type=float, default=0.35, help="YOLO confidence threshold")
    parser.add_argument(
        "--rotate",
        type=int,
        choices=(0, 90, 180, 270),
        default=90,
        help="clockwise camera frame rotation in degrees (default: 90)",
    )
    parser.add_argument("--imgsz", type=int, default=None, help="optional YOLO inference size override")
    parser.add_argument("--family", default="DICT_APRILTAG_25h9", help="AprilTag family")
    parser.add_argument("--calibration", type=Path, default=None, help="optional layout/calibration JSON path")
    parser.add_argument("--recal-interval", type=float, default=0.25, help="periodic E/W/S/N recalibration period in seconds")
    parser.add_argument("--track-tag", type=int, default=0, help="AprilTag ID to auto-track with Pan-Tilt (-1 to disable, default: 0)")
    parser.add_argument("--patrol", action="store_true", help="Sweep E/W/S/N continuously to maintain the global world map")
    parser.add_argument("--scan-once", action="store_true", help="Run one initial E/W/S/N Pose-Graph scan, freeze static map, then track Boat ID #0")
    parser.add_argument("--fixed-tag-mm", type=float, default=None, help="Physical side length (mm) of fixed floor tags 1..4")
    parser.add_argument("--boat-tag-mm", type=float, default=None, help="Physical side length (mm) of boat tag #0")
    parser.add_argument("--frozen-map", type=Path, default=None, help="Path to persist/autoload FrozenStaticMap JSON (default: vision/frozen_map.local.json)")
    parser.add_argument("--no-autoload-frozen-map", action="store_true", help="Do not auto-apply saved frozen_map.local.json on startup")
    parser.add_argument("--api-url", default=None, help="optional bridge /api/vision URL (auto-probed if omitted)")
    parser.add_argument(
        "--sessions-dir",
        type=Path,
        default=None,
        help="directory where raw PNG + detection JSON recording sessions are stored",
    )
    args = parser.parse_args()

    worker = CameraWorker(
        camera=args.camera,
        model_key=args.model,
        conf=args.conf,
        imgsz=args.imgsz,
        family=args.family,
        calibration_path=args.calibration,
        recalibrate_interval_s=args.recal_interval,
        api_url=args.api_url,
        track_tag=args.track_tag,
        patrol_enabled=args.patrol,
        scan_once=args.scan_once,
        fixed_tag_mm=args.fixed_tag_mm,
        boat_tag_mm=args.boat_tag_mm,
        frozen_map_path=args.frozen_map,
        autoload_frozen_map=not args.no_autoload_frozen_map,
        sessions_dir=args.sessions_dir,
        rotate_deg=args.rotate,
    )
    worker.start()
    server = CameraServer(("127.0.0.1", args.port), worker)

    def shutdown_handler(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, shutdown_handler)
    signal.signal(signal.SIGTERM, shutdown_handler)
    print(f"Camera stream listening on http://127.0.0.1:{args.port}/camera/status", file=sys.stderr, flush=True)
    try:
        server.serve_forever()
    finally:
        worker.stop()
        server.server_close()


if __name__ == "__main__":
    main()
