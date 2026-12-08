"""Non-blocking raw-frame PNG (0.png..N.png) + per-frame detection JSON session recorder."""

from __future__ import annotations

import json
import os
import secrets
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np


def _atomic_write_json(path: Path, payload: dict) -> None:
    tmp = path.with_name(f".{path.name}.{secrets.token_hex(4)}.tmp")
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def _safe_session_name(name: str) -> str:
    cleaned = name.strip()
    if (
        not cleaned
        or "/" in cleaned
        or "\\" in cleaned
        or ".." in cleaned
        or cleaned.startswith(".")
        or len(cleaned) > 80
    ):
        raise ValueError("invalid record_name")
    return cleaned


class VisionSessionRecorder:
    """Writes untouched raw BGR frames as 0.png..N.png alongside per-frame detection JSON."""

    def __init__(
        self,
        root_dir: Path | str,
        *,
        width: int,
        height: int,
        detector: str = "pink-rule",
        camera: int | str | None = None,
        source_video: str | None = None,
        target_fps: float | None = None,
        write_labels: bool = True,
        session_name: str | None = None,
        max_pending: int = 180,
        workers: int = 2,
    ) -> None:
        self._root_dir = Path(root_dir).expanduser()
        self.session_id = (
            _safe_session_name(session_name)
            if session_name is not None
            else f"session_{datetime.now().strftime('%Y%m%d_%H%M%S')}_{secrets.token_hex(3)}"
        )
        self.session_dir = self._root_dir / self.session_id
        self.images_dir = self.session_dir / "images"
        self.labels_dir = self.session_dir / "labels"
        self.images_dir.mkdir(parents=True, exist_ok=True)
        self._write_labels = bool(write_labels)
        if self._write_labels:
            self.labels_dir.mkdir(parents=True, exist_ok=True)
            (self.session_dir / "data.yaml").write_text(
                "path: .\ntrain: images\nval: images\nnc: 1\nnames:\n  0: victim\n",
                encoding="utf-8",
            )

        self._width = int(width)
        self._height = int(height)
        self._detector = str(detector)
        self._camera = camera
        self._source_video = source_video
        self._target_fps = float(target_fps) if target_fps is not None and target_fps > 0 else None
        self._created_at = datetime.now().astimezone().isoformat()

        self._lock = threading.Lock()
        self._active = True
        self._next_idx = 0
        self._frames_saved = 0
        self._frames_detected = 0
        self._dropped = 0
        self._started_mono_s: float | None = None
        self._last_capture_s: float | None = None
        self._error: str | None = None
        self._records: list[dict] = []
        self._jsonl_handle = (self.session_dir / "detections.jsonl").open("w", encoding="utf-8")

        self._sem = threading.BoundedSemaphore(max(1, int(max_pending)))
        self._executor = ThreadPoolExecutor(max_workers=max(1, int(workers)), thread_name_prefix="session-png")
        self._png_params = [int(cv2.IMWRITE_PNG_COMPRESSION), 1]

    def set_target_fps(self, target_fps: float | None) -> None:
        with self._lock:
            self._target_fps = float(target_fps) if target_fps is not None and target_fps > 0 else None

    def _write_assets(self, frame_idx: int, frame_bgr: np.ndarray, yolo_line: str | None) -> None:
        try:
            img_path = self.images_dir / f"{frame_idx}.png"
            ok = cv2.imwrite(str(img_path), frame_bgr, self._png_params)
            if not ok:
                raise OSError(f"Failed writing {img_path}")
            if yolo_line is not None:
                lbl_path = self.labels_dir / f"{frame_idx}.txt"
                lbl_path.write_text(yolo_line, encoding="utf-8")
            with self._lock:
                self._frames_saved += 1
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self._dropped += 1
                if self._error is None:
                    self._error = str(exc)
        finally:
            self._sem.release()

    def record_frame(
        self,
        raw_frame: np.ndarray,
        *,
        detector: str,
        bbox_xyxy: tuple[int, int, int, int] | list[int] | None,
        water_contact_px: tuple[float, float] | None = None,
        ignored_inside_tag: bool = False,
        target_world_xy_m: tuple[float, float] | None = None,
        boat_pose: dict | None = None,
        tags: list[int] | None = None,
        t_mono_s: float | None = None,
    ) -> bool:
        now_s = time.monotonic() if t_mono_s is None else float(t_mono_s)
        with self._lock:
            if not self._active:
                return False
            if self._target_fps is not None and self._last_capture_s is not None:
                if (now_s - self._last_capture_s) < (1.0 / self._target_fps) - 1e-4:
                    return False
            if not self._sem.acquire(blocking=False):
                self._dropped += 1
                return False
            if self._started_mono_s is None:
                self._started_mono_s = now_s
            self._last_capture_s = now_s
            frame_idx = self._next_idx
            self._next_idx += 1
            t_ms = round(max(0.0, (now_s - self._started_mono_s) * 1000.0), 2)

        frame_copy = raw_frame.copy()
        h, w = frame_copy.shape[:2]

        bbox_out: list[int] | None = None
        bbox_xywh: list[int] | None = None
        bbox_yolo_norm: list[float] | None = None
        detected = False
        if bbox_xyxy is not None and w > 0 and h > 0:
            rx1, ry1, rx2, ry2 = (int(v) for v in bbox_xyxy)
            x1 = max(0, min(w, rx1))
            y1 = max(0, min(h, ry1))
            x2 = max(0, min(w, rx2))
            y2 = max(0, min(h, ry2))
            bw = max(0, x2 - x1)
            bh = max(0, y2 - y1)
            if bw > 0 and bh > 0:
                detected = True
                bbox_out = [x1, y1, x2, y2]
                bbox_xywh = [x1, y1, bw, bh]
                bbox_yolo_norm = [
                    round(((x1 + x2) / 2.0) / w, 6),
                    round(((y1 + y2) / 2.0) / h, 6),
                    round(bw / w, 6),
                    round(bh / h, 6),
                ]

        if self._write_labels:
            if detected and not ignored_inside_tag and bbox_yolo_norm is not None:
                cx_n, cy_n, bw_n, bh_n = bbox_yolo_norm
                yolo_line: str | None = f"0 {cx_n:.6f} {cy_n:.6f} {bw_n:.6f} {bh_n:.6f}\n"
            else:
                yolo_line = ""
        else:
            yolo_line = None

        record = {
            "frame_idx": frame_idx,
            "image": f"images/{frame_idx}.png",
            "label": f"labels/{frame_idx}.txt" if self._write_labels else None,
            "t_ms": t_ms,
            "wall_iso": datetime.now().astimezone().isoformat(),
            "width": int(w),
            "height": int(h),
            "detector": str(detector),
            "detected": detected,
            "bbox_xyxy": bbox_out,
            "bbox_xywh": bbox_xywh,
            "bbox_yolo_norm": bbox_yolo_norm,
            "water_contact_px": (
                [round(float(water_contact_px[0]), 2), round(float(water_contact_px[1]), 2)]
                if water_contact_px is not None
                else None
            ),
            "ignored_inside_tag": bool(ignored_inside_tag),
            "target_world_xy_m": (
                [round(float(target_world_xy_m[0]), 4), round(float(target_world_xy_m[1]), 4)]
                if target_world_xy_m is not None
                else None
            ),
            "boat_pose": dict(boat_pose) if boat_pose is not None else None,
            "tags": [int(t) for t in tags] if tags is not None else [],
        }

        with self._lock:
            self._records.append(record)
            if detected and not ignored_inside_tag:
                self._frames_detected += 1
            if self._jsonl_handle is not None:
                self._jsonl_handle.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
                self._jsonl_handle.flush()
            self._executor.submit(self._write_assets, frame_idx, frame_copy, yolo_line)
        return True

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "active": self._active,
                "session_id": self.session_id,
                "session_dir": str(self.session_dir),
                "frames_saved": self._frames_saved,
                "frames_detected": self._frames_detected,
                "dropped": self._dropped,
                "target_fps": self._target_fps,
                "error": self._error,
            }

    def stop(self) -> dict:
        with self._lock:
            if not self._active:
                meta = self._build_session_meta_locked()
                return meta
            self._active = False
        self._executor.shutdown(wait=True)
        with self._lock:
            if self._jsonl_handle is not None:
                self._jsonl_handle.close()
                self._jsonl_handle = None
            self._records.sort(key=lambda item: int(item["frame_idx"]))
            meta = self._build_session_meta_locked()
            records = list(self._records)
        _atomic_write_json(self.session_dir / "session.json", meta)
        _atomic_write_json(
            self.session_dir / "detections.json",
            {"session": meta, "frames": records},
        )
        return meta

    def _build_session_meta_locked(self) -> dict:
        return {
            "session_id": self.session_id,
            "session_dir": str(self.session_dir),
            "created_at": self._created_at,
            "finished_at": datetime.now().astimezone().isoformat(),
            "width": self._width,
            "height": self._height,
            "detector": self._detector,
            "camera": self._camera,
            "source_video": self._source_video,
            "target_fps": self._target_fps,
            "frames_saved": self._frames_saved,
            "frames_detected": self._frames_detected,
            "dropped": self._dropped,
            "write_labels": self._write_labels,
            "error": self._error,
        }
