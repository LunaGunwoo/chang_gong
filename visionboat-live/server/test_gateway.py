"""Tests for the Pi-specific routes, using loopback only."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import unittest
from unittest.mock import patch
from urllib.error import HTTPError

from server.bridge import Application, MockBoat
from server import test_bridge


class GatewayTests(unittest.TestCase):
    def test_vision_feed_distinguishes_unseen_invalid_and_expired(self):
        call = test_bridge.HttpTests().call
        observation = {"boat": {"x_m": .1, "y_m": .2, "yaw_deg": -45},
                       "target": {"x_m": -.1, "y_m": .3}, "capture_age_ms": 0}
        with test_bridge.running_server() as root:
            with call(root, '/api/vision') as response:
                self.assertEqual(json.load(response), {"fresh": False, "age_ms": None, "observation": None})
            with call(root, '/api/vision', observation) as response:
                self.assertEqual(response.status, 204)
            with call(root, '/api/vision') as response:
                self.assertEqual(json.load(response)['observation'], observation)
            with self.assertRaises(HTTPError) as error:
                call(root, '/api/vision', {**observation, "capture_age_ms": -1})
            self.assertEqual(error.exception.code, 400)
            error.exception.close()
            with call(root, '/api/vision', {**observation, "capture_age_ms": 1000}):
                pass
            with call(root, '/api/vision') as response:
                data = json.load(response)
                self.assertFalse(data['fresh'])
                self.assertIsNone(data['observation'])

    def test_local_gimbal_only_prepares_command_at_startup(self):
        limits = Path(__file__).with_name('pantilt-limits.json').resolve()
        with patch('server.pantilt_bridge.subprocess.Popen') as popen:
            app = Application({'PANTILT_MODE': 'local', 'PANTILT_LIMITS': str(limits)})
            try:
                data = app.handle('GET', '/api/pantilt/status')[1]
                self.assertEqual((data['mode'], data['connected']), ('local', False))
                self.assertIn('--hardware', app.pan.driver.command)
                self.assertNotEqual(app.pan.driver.command[0], 'ssh')
                popen.assert_not_called()
            finally:
                app.close()

    def test_real_mode_relays_http_to_authenticated_mock_firmware(self):
        firmware = MockBoat()
        seen = []

        class EspHandler(BaseHTTPRequestHandler):
            def log_message(self, *_args):
                pass

            def dispatch(self):
                seen.append((self.command, self.path, self.headers.get('Authorization')))
                if self.headers.get('Authorization') != 'Bearer local-test':
                    self.send_error(401)
                    return
                length = int(self.headers.get('Content-Length', 0))
                body = json.loads(self.rfile.read(length)) if length else {}
                status, data = firmware.request(self.command, self.path, body)
                self.send_response(status)
                self.end_headers()
                if data is not None:
                    self.wfile.write(json.dumps(data).encode())

            do_GET = do_POST = dispatch

        with ThreadingHTTPServer(('127.0.0.1', 0), EspHandler) as esp:
            thread = threading.Thread(target=esp.serve_forever, kwargs={"poll_interval": .02}, daemon=True)
            thread.start()
            app = Application({'BOAT_API_MODE': 'esp32', 'BOAT_API_KEY': 'local-test',
                               'BOAT_API_URL': f'http://127.0.0.1:{esp.server_port}'})
            try:
                self.assertEqual(app.handle('GET', '/api/boat/status')[1]['state'], 'stopped')
                armed = app.handle('POST', '/api/boat/arm', {})[1]
                cmd = {"session_id": armed['session_id'], "seq": 1, "steering": .25, "throttle_pct": 70}
                self.assertEqual(app.handle('POST', '/api/boat/control', cmd)[1]['seq'], 1)
                self.assertEqual(app.handle('POST', '/api/boat/stop', {}), (204, None))
                self.assertEqual([method_path for _, method_path, _ in seen],
                                 ['/v1/status', '/v1/arm', '/v1/control', '/v1/stop'])
                self.assertTrue(all(key == 'Bearer local-test' for _, _, key in seen))
            finally:
                app.close()
                esp.shutdown()
                thread.join(timeout=1)
                firmware.close()
