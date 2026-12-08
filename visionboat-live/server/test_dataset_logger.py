import csv
import json
from pathlib import Path
import tempfile
import time
import unittest

from server.bridge import Application


class DatasetLoggerTests(unittest.TestCase):
    def test_arm_control_stop_accumulate_current_state_jsonl_and_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            app = Application({'VISIONBOAT_LOG_DIR': tmp})
            try:
                status_code, _ = app.handle('GET', '/api/boat/status')
                self.assertEqual(status_code, 200)

                arm_code, arm_body = app.handle('POST', '/api/boat/arm', {})
                self.assertEqual(arm_code, 200)
                session_id = arm_body['session_id']

                ctrl_code, _ = app.handle(
                    'POST',
                    '/api/boat/control',
                    {'session_id': session_id, 'seq': 1, 'steering': 0.5, 'throttle_pct': 75},
                )
                self.assertEqual(ctrl_code, 200)

                stop_code, _ = app.handle('POST', '/api/boat/stop', {})
                self.assertEqual(stop_code, 204)

                # Wait briefly for background writer thread to flush all 3 queued rows.
                deadline = time.monotonic() + 2.0
                ds_status = {}
                while time.monotonic() < deadline:
                    _, ds_status = app.handle('GET', '/api/dataset/status')
                    if ds_status.get('rows', 0) >= 3:
                        break
                    time.sleep(0.05)

                self.assertTrue(ds_status['enabled'])
                self.assertFalse(ds_status['failed'])
                self.assertGreaterEqual(ds_status['rows'], 3)
            finally:
                app.close()

            dataset_dir = Path(tmp) / 'datasets'
            jsonl_files = list(dataset_dir.glob('drive-*-current-state.jsonl'))
            csv_files = list(dataset_dir.glob('drive-*-current-state.csv'))
            self.assertEqual(len(jsonl_files), 1)
            self.assertEqual(len(csv_files), 1)

            jsonl_rows = [json.loads(line) for line in jsonl_files[0].read_text(encoding='utf-8').splitlines() if line]
            self.assertEqual([row['event'] for row in jsonl_rows], ['arm', 'control', 'stop'])
            ctrl_row = jsonl_rows[1]
            self.assertEqual(ctrl_row['ack_steering'], 0.5)
            self.assertEqual(ctrl_row['ack_throttle_pct'], 75)
            self.assertEqual(ctrl_row['cmd_steering'], 0.5)
            self.assertEqual(ctrl_row['cmd_throttle_pct'], 75)
            self.assertIsNotNone(ctrl_row['accel_z_mps2'])

            with csv_files[0].open('r', encoding='utf-8', newline='') as handle:
                csv_rows = list(csv.DictReader(handle))
            self.assertEqual(len(csv_rows), 3)
            self.assertEqual(csv_rows[1]['event'], 'control')
            self.assertEqual(csv_rows[1]['ack_throttle_pct'], '75')


if __name__ == '__main__':
    unittest.main()
