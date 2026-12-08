"""Non-blocking current_state dataset accumulator (JSONL + CSV) for laptop runs."""

from __future__ import annotations

import csv
from datetime import datetime, timezone
import json
import logging
from pathlib import Path
import queue
import threading

DATASET_COLUMNS = (
    'ts_wall_iso',
    't_ms',
    'run_id',
    'mode',
    'episode',
    'event',
    'seq',
    'cmd_steering',
    'cmd_throttle_pct',
    'ack_steering',
    'ack_throttle_pct',
    'boat_state',
    'stop_reason',
    'boat_x_m',
    'boat_y_m',
    'boat_yaw_deg',
    'speed_mps',
    'yaw_rate_dps',
    'target_x_m',
    'target_y_m',
    'pose_source',
    'vision_age_ms',
    'imu_age_ms',
    'accel_x_mps2',
    'accel_y_mps2',
    'accel_z_mps2',
    'gyro_x_dps',
    'gyro_y_dps',
    'gyro_z_dps',
    'mag_x_ut',
    'mag_y_ut',
    'mag_z_ut',
)


class StateDatasetLogger:
    """Append current_state + action rows to JSONL and CSV off the HTTP thread."""

    def __init__(self, directory: str | Path | None, run_id: str, mode: str) -> None:
        self.run_id = run_id
        self.mode = mode
        self._lock = threading.Lock()
        self._queue: queue.Queue[dict] = queue.Queue(maxsize=4096)
        self._stop = threading.Event()
        self._failed = threading.Event()
        self._rows = 0
        self._dropped = 0
        self._dir: str | None = None
        self._jsonl_path: str | None = None
        self._csv_path: str | None = None
        self._jsonl_handle = None
        self._csv_handle = None
        self._csv_writer = None
        self._thread: threading.Thread | None = None

        if not directory:
            return

        dataset_dir = Path(directory).expanduser() / 'datasets'
        dataset_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
        slug = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + run_id
        jsonl_file = dataset_dir / f'drive-{slug}-current-state.jsonl'
        csv_file = dataset_dir / f'drive-{slug}-current-state.csv'

        try:
            self._jsonl_handle = jsonl_file.open('x', encoding='utf-8')
            self._csv_handle = csv_file.open('x', encoding='utf-8', newline='')
            self._csv_writer = csv.DictWriter(self._csv_handle, DATASET_COLUMNS, extrasaction='ignore')
            self._csv_writer.writeheader()
            self._csv_handle.flush()
        except OSError:
            for handle in (self._jsonl_handle, self._csv_handle):
                if handle is not None:
                    handle.close()
            self._jsonl_handle = None
            self._csv_handle = None
            self._csv_writer = None
            raise

        self._dir = str(dataset_dir)
        self._jsonl_path = str(jsonl_file)
        self._csv_path = str(csv_file)
        self._thread = threading.Thread(target=self._run, name='visionboat-dataset', daemon=True)
        self._thread.start()

    @property
    def enabled(self) -> bool:
        return self._thread is not None

    def _run(self) -> None:
        try:
            while not self._stop.is_set() or not self._queue.empty():
                try:
                    row = self._queue.get(timeout=0.1)
                except queue.Empty:
                    continue
                self._jsonl_handle.write(json.dumps(row, allow_nan=False) + '\n')
                self._jsonl_handle.flush()
                self._csv_writer.writerow(row)
                self._csv_handle.flush()
                with self._lock:
                    self._rows += 1
        except (OSError, ValueError, TypeError) as error:
            self._failed.set()
            logging.warning('State dataset logger failed: %s', type(error).__name__)
        finally:
            for handle in (self._jsonl_handle, self._csv_handle):
                if handle is not None:
                    try:
                        handle.close()
                    except OSError:
                        self._failed.set()

    def record(self, row: dict) -> None:
        if not self._thread or self._stop.is_set() or self._failed.is_set():
            return
        normalized = {col: row.get(col) for col in DATASET_COLUMNS}
        if normalized.get('ts_wall_iso') is None:
            normalized['ts_wall_iso'] = datetime.now(timezone.utc).isoformat()
        normalized['run_id'] = self.run_id
        normalized['mode'] = self.mode
        try:
            self._queue.put_nowait(normalized)
        except queue.Full:
            with self._lock:
                self._dropped += 1

    def status(self) -> dict:
        with self._lock:
            return {
                'enabled': self.enabled,
                'dir': self._dir,
                'jsonl_file': self._jsonl_path,
                'csv_file': self._csv_path,
                'rows': self._rows,
                'dropped': self._dropped,
                'failed': self._failed.is_set(),
            }

    def close(self) -> None:
        if not self._thread:
            return
        self._stop.set()
        self._thread.join(timeout=2.0)
