"""Exercise synchronization, motor acknowledgements, and CSV semantics without devices."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from server import test_bridge
from server.telemetry import DriveTelemetry


def frame(x=0.0, age=0, *, valid=True):
    return {
        'boat': {'x_m': x, 'y_m': 0.1, 'yaw_deg': 4.0} if valid else None,
        'target': {'x_m': 0.2, 'y_m': 0.3},
        'capture_age_ms': age,
    }


def rows(attachment):
    return list(csv.DictReader(attachment.data.decode().splitlines()))


class DriveTelemetryTests(unittest.TestCase):
    def test_signed_command_uses_poses_before_send_and_after_valid_ack(self):
        log = DriveTelemetry('esp32', {}, clock=lambda: 1300)
        log.on_arm('private-session-id', 1000)
        log.on_vision(frame(0.01), 1100)
        request = {'session_id': 'private-session-id'}
        candidate = log.command_started(request, 1140)
        reply = {'seq': 4, 'output': {'steering': -0.1, 'throttle_pct': -44}}
        log.on_control(request, reply, 1160, candidate)
        # The frame arrived after the ACK, but was captured before it.
        log.on_vision(frame(0.015, 40), 1190)
        self.assertEqual(rows(log.csv('telemetry'))[-1]['throttle_pct'], '0')
        self.assertEqual(rows(log.csv('transitions')), [])
        log.on_vision(frame(0.02, 10), 1280)
        attachment = log.csv('transitions')
        self.assertNotIn(b'private-session-id', attachment.data)
        transition, = rows(attachment)
        self.assertEqual(transition['mode'], 'esp32')
        self.assertEqual(transition['throttle_pct'], '-44')
        self.assertEqual(transition['seq'], '4')
        self.assertEqual(transition['action_sent_ms'], '1140')
        self.assertEqual(transition['next_t_ms'], '1270.0')
        self.assertEqual(transition['state_target_x_m'], '0.2')
        self.assertEqual(rows(log.csv('telemetry'))[-1]['throttle_pct'], '-44')

    def test_loss_invalidates_training_label_and_stops_reuse(self):
        log = DriveTelemetry('esp32', {}, clock=lambda: 1260)
        log.on_arm('a', 1000)
        log.on_vision(frame(0.01), 1100)
        request = {'session_id': 'a'}
        candidate = log.command_started(request, 1140)
        log.on_control(request, {'seq': 1, 'output': {'steering': 0, 'throttle_pct': 75}}, 1160, candidate)
        log.on_vision(frame(valid=False), 1170)
        self.assertIsNone(log.snapshot()['pose'])
        self.assertIsNone(log.command_started(request, 1175))
        log.on_vision(frame(0.012), 1200)
        self.assertEqual(rows(log.csv('transitions')), [])

    def test_stale_and_rejected_camera_fixes_do_not_create_rows(self):
        log = DriveTelemetry('esp32', {}, clock=lambda: 1300)
        log.on_vision(frame(0.01), 1000)
        log.on_vision(frame(0.5), 1050)  # impossible position jump
        log.on_vision(frame(0.3, 800), 1900)
        self.assertEqual(len(rows(log.csv('telemetry'))), 1)

    def test_disk_and_memory_counts_remain_separate(self):
        with TemporaryDirectory() as tmp:
            log = DriveTelemetry('mock', {'VISIONBOAT_LOG_DIR': tmp}, clock=lambda: 1300, capacity=2)
            for stamp in (1000, 1100, 1200):
                log.on_vision(frame(), stamp)
            log.close()
            state_path, = Path(tmp).glob('*-telemetry.csv')
            with state_path.open(encoding='utf-8', newline='') as handle:
                self.assertEqual(len(list(csv.DictReader(handle))), 3)
            snapshot = log.snapshot()
            self.assertEqual(snapshot['recording']['state_rows'], 2)
            self.assertTrue(snapshot['recording']['disk_enabled'])
            self.assertEqual(len(rows(log.csv('telemetry'))), 2)

    def test_telemetry_csv_uses_correct_content_type_and_http_guards(self):
        call = test_bridge.HttpTests().call
        with test_bridge.running_server() as url:
            with call(url, '/api/telemetry') as response:
                initial = json.load(response)
                self.assertEqual(initial['source'], 'waiting')
                self.assertEqual(initial['history'], [])
            with call(url, '/api/boat/status') as response:
                self.assertEqual(json.load(response)['state'], 'stopped')
            with call(url, '/api/vision', frame()) as response:
                self.assertEqual(response.status, 204)
            with call(url, '/api/telemetry') as response:
                latest = json.load(response)
                self.assertIsNotNone(latest['pose'])
                self.assertEqual(latest['recording']['state_rows'], 1)
                self.assertEqual(latest['mode'], 'mock')
            with call(url, '/api/telemetry.csv') as response:
                self.assertEqual(response.headers.get_content_type(), 'text/csv')
                self.assertTrue(response.headers['Content-Disposition'].startswith('attachment;'))
                saved, = csv.DictReader(response.read().decode().splitlines())
                self.assertEqual(saved['mode'], 'mock')
                self.assertEqual(saved['stop_reason'], 'boot')
                self.assertEqual(saved['gyro_z_dps'], '0.0')
