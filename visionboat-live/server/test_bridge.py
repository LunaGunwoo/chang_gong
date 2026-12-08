"""Hardware-free API contract tests. All requests stay on loopback or fake openers."""
import contextlib
from io import BytesIO
import json
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError, URLError
from urllib.request import Request, build_opener, ProxyHandler

from server.bridge import ApiError, Application, BoatWebBoat, Esp32Boat, MockBoat, PanTilt, make_server, validate_reply


class MockContractTests(unittest.TestCase):
    def setUp(self):
        self.boat = MockBoat(watchdog_ms=120)

    def tearDown(self):
        self.boat.close()

    def arm(self):
        return self.boat.request('POST', '/v1/arm', {})[1]['session_id']

    def command(self, session, seq=1, **patches):
        return {'session_id': session, 'seq': seq, 'steering': .25, 'throttle_pct': 70, **patches}

    def test_arm_neutral_ack_and_session_is_new_after_stop(self):
        first = self.arm()
        self.assertRegex(first, r'^[0-9a-f]{32}$')
        self.assertEqual(self.boat.snapshot()['output'], {'steering': 0.0, 'throttle_pct': 0})
        self.boat.request('POST', '/v1/stop', {})
        self.assertNotEqual(first, self.arm())

    def test_acknowledges_applied_sequence_and_output(self):
        command = self.command(self.arm(), seq=9)
        status, ack = self.boat.request('POST', '/v1/control', command)
        self.assertEqual((status, ack), (200, {'seq': 9, 'output': {'steering': .25, 'throttle_pct': 70}}))
        self.assertEqual(self.boat.snapshot()['last_seq'], 9)

    def test_duplicate_sequence_does_not_apply_again(self):
        session = self.arm()
        self.boat.request('POST', '/v1/control', self.command(session))
        with self.assertRaises(ApiError) as error:
            self.boat.request('POST', '/v1/control', self.command(session, steering=-.5))
        self.assertEqual(error.exception.code, 'stale_seq')
        self.assertEqual(self.boat.snapshot()['output']['steering'], .25)

    def test_stop_invalidates_old_session_and_is_idempotent(self):
        session = self.arm()
        self.boat.request('POST', '/v1/stop', {})
        self.boat.request('POST', '/v1/stop', {})
        with self.assertRaises(ApiError) as error:
            self.boat.request('POST', '/v1/control', self.command(session))
        self.assertEqual(error.exception.code, 'invalid_session')
        self.assertEqual(self.boat.snapshot()['stop_reason'], 'requested')

    def test_forward_only_minimum_and_type_validation(self):
        session = self.arm()
        for patch_value in ({'throttle_pct': -1}, {'throttle_pct': 1}, {'throttle_pct': 101},
                            {'throttle_pct': 70.0}, {'throttle_pct': True}, {'steering': float('nan')},
                            {'steering': 2}, {'seq': True}, {'seq': 0}, {'seq': 4294967296}):
            with self.subTest(patch=patch_value), self.assertRaises(ApiError):
                self.boat.request('POST', '/v1/control', self.command(session, **patch_value))
        self.assertIsNone(self.boat.snapshot()['last_seq'])
        self.assertEqual(self.boat.snapshot()['output']['throttle_pct'], 0)

    def test_zero_throttle_allows_steering(self):
        self.boat.request('POST', '/v1/control', self.command(self.arm(), steering=-1, throttle_pct=0))
        self.assertEqual(self.boat.snapshot()['output'], {'steering': -1.0, 'throttle_pct': 0})

    def test_watchdog_stops_without_any_http_or_status_request(self):
        self.boat.request('POST', '/v1/control', self.command(self.arm()))
        time.sleep(.17)
        # Access the fields directly: snapshot/request must not be needed to trip the timer.
        with self.boat.lock:
            self.assertEqual(self.boat.state, 'stopped')
            self.assertEqual(self.boat.reason, 'watchdog_timeout')
            self.assertIsNone(self.boat.session)
            self.assertEqual(self.boat.throttle, 0)

    def test_status_polling_does_not_renew_watchdog(self):
        self.arm()
        for _ in range(8):
            self.boat.request('GET', '/v1/status', None)
            time.sleep(.025)
        self.assertEqual(self.boat.snapshot()['stop_reason'], 'watchdog_timeout')

    def test_invalid_commands_do_not_renew_watchdog(self):
        session = self.arm()
        for _ in range(8):
            with self.assertRaises(ApiError):
                self.boat.request('POST', '/v1/control', self.command(session, throttle_pct=3))
            time.sleep(.025)
        self.assertEqual(self.boat.snapshot()['stop_reason'], 'watchdog_timeout')

    def test_wifi_loss_stops_and_recovery_requires_new_arm(self):
        old = self.arm()
        self.boat.request('POST', '/v1/control', self.command(old))
        self.boat.set_link(False)
        self.assertEqual(self.boat.snapshot()['stop_reason'], 'wifi_lost')
        self.boat.set_link(True)
        with self.assertRaises(ApiError):
            self.boat.request('POST', '/v1/control', self.command(old))
        self.assertNotEqual(old, self.arm())


class ReverseTests(unittest.TestCase):
    def setUp(self):
        self.boat = MockBoat(watchdog_ms=500, direction_change_delay_ms=60)
        self.session = self.boat.request('POST', '/v1/arm', {})[1]['session_id']
        self.seq = 0

    def tearDown(self):
        self.boat.close()

    def send(self, throttle):
        self.seq += 1
        return self.boat.request('POST', '/v1/control', {'session_id': self.session, 'seq': self.seq, 'steering': 0, 'throttle_pct': throttle})

    def test_reverse_capability_and_signed_ack(self):
        status = self.boat.snapshot()
        self.assertEqual(status['api_version'], '0.3.0')
        self.assertTrue(status['limits']['reverse_supported'])
        self.assertEqual(status['limits']['min_reverse_throttle_pct'], 30)
        self.assertEqual(self.send(-100)[1]['output']['throttle_pct'], -100)
        self.assertEqual(self.boat.snapshot()['output']['throttle_pct'], -100)

    def test_reverse_below_minimum_is_rejected(self):
        with self.assertRaises(ApiError) as error:
            self.send(-29)
        self.assertEqual(error.exception.code, 'invalid_command')
        self.assertEqual(self.boat.snapshot()['output']['throttle_pct'], 0)

    def test_forward_to_reverse_requires_zero_and_delay(self):
        self.send(70)
        with self.assertRaises(ApiError) as error:
            self.send(-30)
        self.assertEqual(error.exception.code, 'direction_change_requires_neutral')
        self.assertEqual(self.boat.snapshot()['output']['throttle_pct'], 70)
        self.send(0)
        with self.assertRaises(ApiError):
            self.send(-30)
        time.sleep(.08)
        self.assertEqual(self.send(-30)[1]['output']['throttle_pct'], -30)

    def test_reverse_to_forward_requires_zero_and_delay(self):
        self.send(-30)
        with self.assertRaises(ApiError):
            self.send(70)
        self.send(0)
        time.sleep(.08)
        self.assertEqual(self.send(70)[1]['output']['throttle_pct'], 70)

    def test_repeated_zero_does_not_restart_neutral_clock(self):
        self.send(70)
        self.send(0)
        started = self.boat.direction_guard.neutral_since
        for _ in range(4):
            time.sleep(.02)
            self.send(0)
            self.assertEqual(self.boat.direction_guard.neutral_since, started)
        self.assertEqual(self.send(-30)[1]['output']['throttle_pct'], -30)

    def test_stop_and_arm_cannot_bypass_neutral_delay(self):
        self.send(70)
        self.boat.request('POST', '/v1/stop', {})
        started = self.boat.direction_guard.neutral_since
        self.session = self.boat.request('POST', '/v1/arm', {})[1]['session_id']
        self.assertEqual(self.boat.direction_guard.neutral_since, started)
        with self.assertRaises(ApiError):
            self.send(-30)
        time.sleep(.08)
        self.assertEqual(self.send(-30)[1]['output']['throttle_pct'], -30)

    def test_legacy_device_rejects_reverse(self):
        legacy = MockBoat(reverse_supported=False)
        try:
            status = legacy.snapshot()
            self.assertNotIn('api_version', status)
            session = legacy.request('POST', '/v1/arm', {})[1]['session_id']
            with self.assertRaises(ApiError) as error:
                legacy.request('POST', '/v1/control', {'session_id': session, 'seq': 1, 'steering': 0, 'throttle_pct': -30})
            self.assertEqual(error.exception.code, 'reverse_not_supported')
        finally:
            legacy.close()


class FakeResponse:
    def __init__(self, body, status=200):
        self.status = status
        self.raw = json.dumps(body).encode()
    def read(self, limit):
        return self.raw[:limit]
    def __enter__(self):
        return self
    def __exit__(self, *args):
        pass


class FakeOpener:
    def __init__(self, reply=None, error=None):
        self.reply, self.error, self.calls = reply, error, []
    def open(self, request, timeout):
        self.calls.append((request, timeout))
        if self.error:
            raise self.error
        return FakeResponse(self.reply)


class ProxyTests(unittest.TestCase):
    def test_configuration_requires_origin_and_secret(self):
        for url in ('file:///tmp/api', 'http://user:password@host', 'http://host/path', 'http://host?x=1'):
            with self.subTest(url=url), self.assertRaises(ValueError):
                Esp32Boat(url, 'test-secret')
        with self.assertRaises(ValueError):
            Esp32Boat('http://esp32.local', '')

    def test_adds_bearer_server_side_and_calls_once(self):
        opener = FakeOpener({'session_id': 'a' * 32, 'watchdog_ms': 500})
        boat = Esp32Boat('http://esp32.local', 'server-only-test-secret', opener=opener)
        _, body = boat.request('POST', '/v1/arm', {})
        self.assertEqual(len(opener.calls), 1)
        request, timeout = opener.calls[0]
        self.assertEqual(request.get_header('Authorization'), 'Bearer server-only-test-secret')
        self.assertEqual(request.full_url, 'http://esp32.local/v1/arm')
        self.assertLess(timeout, .5)
        self.assertNotIn('server-only-test-secret', json.dumps(body))

    def test_transport_error_does_not_retry_or_leak_details(self):
        opener = FakeOpener(error=URLError('token=private-secret host=private-host'))
        boat = Esp32Boat('http://esp32.local', 'private-secret', opener=opener)
        with self.assertRaises(ApiError) as error:
            boat.request('POST', '/v1/arm', {})
        self.assertEqual(len(opener.calls), 1)
        self.assertNotIn('private', str(error.exception))

    def test_upstream_error_body_is_not_exposed(self):
        opener = FakeOpener(error=HTTPError('http://private-host', 401, 'private-secret', {}, BytesIO(b'{"debug":"private-secret"}')))
        boat = Esp32Boat('http://esp32.local', 'private-secret', opener=opener)
        with self.assertRaises(ApiError) as error:
            boat.request('POST', '/v1/arm', {})
        self.assertEqual((error.exception.status, error.exception.code), (401, 'unauthorized'))
        self.assertNotIn('private', str(error.exception))

    def test_rejects_extra_upstream_fields_and_mismatched_ack(self):
        for reply in ({'session_id': 'a' * 32, 'watchdog_ms': 500, 'api_key': 'private-secret'},
                      {'session_id': 'not-valid', 'watchdog_ms': 500}):
            with self.subTest(reply=reply), self.assertRaises(ApiError):
                Esp32Boat('http://esp32.local', 'private-secret', opener=FakeOpener(reply)).request('POST', '/v1/arm', {})
        reply = {'seq': 3, 'output': {'steering': .2, 'throttle_pct': 70}}
        command = {'session_id': 'a' * 32, 'seq': 2, 'steering': .2, 'throttle_pct': 70}
        with self.assertRaises(ApiError):
            Esp32Boat('http://esp32.local', 'test-secret', opener=FakeOpener(reply)).request('POST', '/v1/control', command)

    def test_proxy_reverse_requires_recent_v03_capability(self):
        command = {'session_id': 'a' * 32, 'seq': 1, 'steering': 0, 'throttle_pct': -30}
        opener = FakeOpener({'seq': 1, 'output': {'steering': 0, 'throttle_pct': -30}})
        proxy = Esp32Boat('http://esp32.local', 'test-secret', opener=opener)
        with self.assertRaises(ApiError) as error:
            proxy.request('POST', '/v1/control', command)
        self.assertEqual(error.exception.code, 'reverse_not_supported')
        self.assertEqual(len(opener.calls), 0)
        legacy = MockBoat(reverse_supported=False)
        modern = MockBoat()
        try:
            proxy.last_status = legacy.snapshot()
            with self.assertRaises(ApiError):
                proxy.request('POST', '/v1/control', command)
            proxy.last_status = modern.snapshot()
            self.assertEqual(proxy.request('POST', '/v1/control', command)[1]['output']['throttle_pct'], -30)
        finally:
            legacy.close()
            modern.close()

    def test_status_validator_accepts_legacy_and_v03_but_not_forged_negative(self):
        legacy, modern = MockBoat(reverse_supported=False), MockBoat()
        try:
            self.assertEqual(validate_reply('/v1/status', legacy.snapshot())['state'], 'stopped')
            self.assertEqual(validate_reply('/v1/status', modern.snapshot())['api_version'], '0.3.0')
            invalid = legacy.snapshot()
            invalid['output']['throttle_pct'] = -30
            with self.assertRaises(ApiError):
                validate_reply('/v1/status', invalid)
            invalid = modern.snapshot()
            invalid['limits']['direction_change_delay_ms'] = -1
            with self.assertRaises(ApiError):
                validate_reply('/v1/status', invalid)
        finally:
            legacy.close()
            modern.close()

    def test_optional_reverse_fields_when_capability_false_do_not_enable_reverse(self):
        mock = MockBoat(reverse_supported=False)
        try:
            status = mock.snapshot()
            status['limits']['reverse_supported'] = False
            status['limits']['direction_change_delay_ms'] = 300
            self.assertFalse(validate_reply('/v1/status', status)['limits']['reverse_supported'])
            status['limits']['min_reverse_throttle_pct'] = 0
            with self.assertRaises(ApiError):
                validate_reply('/v1/status', status)
        finally:
            mock.close()

    def test_known_reverse_error_code_preserved_without_upstream_text(self):
        opener = FakeOpener(error=HTTPError('http://private-host', 409, 'private-secret', {}, BytesIO(b'{"code":"direction_change_requires_neutral","message":"private-secret"}')))
        proxy = Esp32Boat('http://esp32.local', 'private-secret', opener=opener)
        with self.assertRaises(ApiError) as error:
            proxy.request('POST', '/v1/arm', {})
        self.assertEqual(error.exception.code, 'direction_change_requires_neutral')
        self.assertNotIn('private', str(error.exception))

    def test_redirects_are_disabled(self):
        from server.bridge import NoRedirect
        self.assertIsNone(NoRedirect().redirect_request(None, None, 302, '', {}, 'http://other-host'))

    def test_configured_metadata_never_contains_secret_or_target(self):
        app = Application({'BOAT_API_MODE': 'esp32', 'BOAT_API_URL': 'http://private-device', 'BOAT_API_KEY': 'private-secret'})
        try:
            _, meta = app.handle('GET', '/api/connection')
            self.assertEqual(meta['mode'], 'esp32')
            self.assertTrue(meta['configured'])
            self.assertNotIn('private', json.dumps(meta))
        finally:
            app.close()

    def test_missing_real_config_is_unavailable_without_network(self):
        app = Application({'BOAT_API_MODE': 'esp32'})
        try:
            self.assertFalse(app.handle('GET', '/api/connection')[1]['configured'])
            with self.assertRaises(ApiError) as error:
                app.handle('GET', '/api/boat/status')
            self.assertEqual(error.exception.code, 'not_configured')
        finally:
            app.close()


class PanTiltTests(unittest.TestCase):
    def test_mock_session_limits_and_commanded_feedback(self):
        pan = PanTilt()
        _, connected = pan.request('POST', 'connect', {})
        self.assertTrue(connected['connected'])
        self.assertEqual(connected['feedback'], 'commanded')
        session = connected['session']
        with self.assertRaises(ApiError):
            pan.request('POST', 'set', {'session': session, 'pan_deg': 10, 'tilt_deg': 90})
        with self.assertRaises(ApiError):
            pan.request('POST', 'set', {'session': session, 'pan_deg': 64.9, 'tilt_deg': 90})
        _, status = pan.request('POST', 'set', {'session': session, 'pan_deg': 65, 'tilt_deg': 90})
        self.assertEqual(status['pan_deg'], 65.0)
        _, status = pan.request('POST', 'set', {'session': session, 'pan_deg': 100, 'tilt_deg': 45})
        self.assertEqual((status['pan_deg'], status['tilt_deg']), (100, 45))
        _, status = pan.request('POST', 'release', {'session': session})
        self.assertFalse(status['connected'])
        with self.assertRaises(ApiError):
            pan.request('POST', 'set', {'session': session, 'pan_deg': 100, 'tilt_deg': 45})

    def test_stale_release_cannot_close_new_session(self):
        pan = PanTilt()
        old = pan.request('POST', 'connect', {})[1]['session']
        current = pan.request('POST', 'connect', {})[1]['session']
        with self.assertRaises(ApiError):
            pan.request('POST', 'release', {'session': old})
        self.assertTrue(pan.status()['connected'])
        self.assertEqual(pan.session, current)
        pan.request('POST', 'release', {'session': current})
        with self.assertRaises(ApiError):
            pan.request('POST', 'set', {'session': current, 'pan_deg': 90, 'tilt_deg': 90})

    def test_constructing_pi_mode_does_not_launch_ssh(self):
        with patch('server.pantilt_bridge.subprocess.Popen') as popen:
            app = Application({'PANTILT_MODE': 'pi'})
            try:
                self.assertEqual(app.handle('GET', '/api/pantilt/status')[1]['mode'], 'pi')
                popen.assert_not_called()
            finally:
                app.close()

    def test_pca9685_recovers_stale_50hz_state_and_rejects_foreign_state(self):
        from server.pantilt_driver import FULL_OFF, MODE1, MODE2, PRESCALE, Pca9685Output, SERVO_PRESCALE

        class FakeTransport:
            def __init__(self, *, ch2_off=FULL_OFF, prescale=SERVO_PRESCALE):
                self.regs = {MODE1: 0x21, MODE2: 0x04, PRESCALE: prescale}
                for reg in range(0x09, 0x46, 4):
                    self.regs[reg] = 0x00 if reg in (0x09, 0x0D) else (ch2_off if reg == 0x11 else FULL_OFF)
                for reg in range(0x06, 0x0E):
                    if reg not in self.regs:
                        self.regs[reg] = 0

            def read(self, address, register, count=1):
                if address == 0x29 and register == 0xB2:
                    return (0x50,)
                return tuple(self.regs.get(register + i, 0) for i in range(count))

            def write(self, address, register, *values):
                self.regs[register if False else register] = values[0]
                auto_inc = bool(self.regs.get(MODE1, 0) & 0x20)
                if auto_inc:
                    for i, v in enumerate(values):
                        self.regs[register + i] = v

        # 1) Stale self 50Hz (S0/S1 active, ch2..15 FULL_OFF) recovers and release restores idle 0x11/0x1E
        t_ok = FakeTransport()
        out = Pca9685Output(t_ok)
        out.set_position(95.0, 88.0)
        self.assertEqual(t_ok.regs[MODE1], 0x21)
        out.release()
        self.assertEqual((t_ok.regs[MODE1], t_ok.regs[PRESCALE]), (0x11, 0x1E))
        self.assertTrue(out.outputs_off())

        # 2) Foreign state (channel 2 active or wrong prescale) must still raise
        for bad in (FakeTransport(ch2_off=0x00), FakeTransport(prescale=0x30)):
            with self.assertRaises(RuntimeError):
                Pca9685Output(bad).set_position(90.0, 90.0)


@contextlib.contextmanager
def running_server():
    app = Application({})
    server = make_server(app, 0)
    thread = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': .02}, daemon=True)
    thread.start()
    try:
        yield f'http://127.0.0.1:{server.server_address[1]}'
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1)
        app.close()


class HttpTests(unittest.TestCase):
    def call(self, root, path, body=None, **headers):
        data = None if body is None else (body if isinstance(body, bytes) else json.dumps(body).encode())
        request = Request(root + path, data=data, headers={'Content-Type': 'application/json', **headers})
        return build_opener(ProxyHandler({})).open(request, timeout=1)

    def test_http_mock_roundtrip_and_no_store(self):
        with running_server() as root:
            with self.call(root, '/api/connection') as response:
                self.assertEqual(json.load(response)['mode'], 'mock')
                self.assertEqual(response.headers['Cache-Control'], 'no-store')
            with self.call(root, '/api/boat/arm', {}) as response:
                session = json.load(response)['session_id']
            with self.call(root, '/api/boat/control', {'session_id': session, 'seq': 1, 'steering': -.5, 'throttle_pct': 70}) as response:
                self.assertEqual(json.load(response)['seq'], 1)
            with self.call(root, '/api/boat/stop', {}) as response:
                self.assertEqual(response.status, 204)
                self.assertEqual(response.read(), b'')

    def test_host_and_foreign_origin_rejected(self):
        with running_server() as root:
            for headers in ({'Host': 'evil.example'}, {'Origin': 'https://evil.example'}, {'Sec-Fetch-Site': 'cross-site'}):
                with self.subTest(headers=headers), self.assertRaises(HTTPError) as error:
                    self.call(root, '/api/boat/arm', {}, **headers)
                self.assertEqual(error.exception.code, 403)
                error.exception.close()

    def test_non_json_nan_duplicate_fields_and_extra_fields_rejected(self):
        with running_server() as root:
            for body in (b'[]', b'{"seq":NaN}', b'{"x":1,"x":2}', b'{"extra":1}'):
                with self.subTest(body=body), self.assertRaises(HTTPError) as error:
                    self.call(root, '/api/boat/arm', body)
                self.assertEqual(error.exception.code, 400)
                error.exception.close()

    def test_wifi_fault_endpoint_is_mock_only(self):
        with running_server() as root:
            with self.call(root, '/api/mock/link', {'connected': False}) as response:
                self.assertFalse(json.load(response)['connected'])
            with self.assertRaises(HTTPError) as error:
                self.call(root, '/api/boat/status')
            self.assertEqual(error.exception.code, 503)
            error.exception.close()
            with self.call(root, '/api/mock/link', {'connected': True}):
                pass
            with self.call(root, '/api/boat/status') as response:
                self.assertEqual(json.load(response)['stop_reason'], 'wifi_lost')

    def test_http11_keepalive_reuses_socket_and_closes_on_error(self):
        import http.client
        from urllib.parse import urlsplit

        with running_server() as root:
            parsed = urlsplit(root)
            conn = http.client.HTTPConnection(parsed.hostname, parsed.port, timeout=1.0)
            try:
                conn.request('GET', '/api/connection')
                r1 = conn.getresponse()
                self.assertEqual(r1.status, 200)
                self.assertEqual(r1.version, 11)
                self.assertFalse(r1.will_close)
                self.assertEqual(json.loads(r1.read())['mode'], 'mock')
                sock_id = id(conn.sock)

                conn.request('POST', '/api/boat/arm', body=b'{}', headers={'Content-Type': 'application/json'})
                r2 = conn.getresponse()
                self.assertEqual(r2.status, 200)
                self.assertFalse(r2.will_close)
                self.assertEqual(id(conn.sock), sock_id)
                self.assertIn('session_id', json.loads(r2.read()))

                conn.request('POST', '/api/boat/stop', body=b'{}', headers={'Content-Type': 'application/json'})
                r3 = conn.getresponse()
                self.assertEqual(r3.status, 204)
                self.assertIsNone(r3.getheader('Content-Length'))
                self.assertFalse(r3.will_close)
                self.assertEqual(r3.read(), b'')
                self.assertEqual(id(conn.sock), sock_id)

                conn.request('POST', '/api/boat/arm', body=b'{}', headers={'Content-Type': 'application/json', 'Host': 'evil.example'})
                r4 = conn.getresponse()
                self.assertEqual(r4.status, 403)
                self.assertTrue(r4.will_close)
                r4.read()
            finally:
                conn.close()


class BoatWebTests(unittest.TestCase):
    def test_boat_web_roundtrip_matches_v1_contract(self):
        class FakeBoatWebOpener:
            def __init__(self):
                self.calls = []
                self.armed = False

            def open(self, req, timeout=None):
                path = req.full_url.split('10.175.67.117', 1)[1]
                body = req.data.decode() if req.data else ''
                self.calls.append((req.get_method(), path, body, dict(req.header_items())))
                if path == '/api/status':
                    payload = {
                        'firmware': 'boat_web',
                        'ip': '10.175.67.117',
                        'rssi': -52,
                        'uptime_ms': 12345,
                        'armed': self.armed,
                        'fault': False,
                        'stop_reason': 'boot',
                        'drive': {'direction': 0, 'percent': 0, 'pwm': 0, 'stby': False, 'reversing': False},
                        'servo': {'position': 0, 'pulse_us': 1500},
                        'limits': {'min_percent': 70, 'max_percent': 100, 'left_us': 1000, 'center_us': 1500, 'right_us': 2000},
                    }
                    return FakeResponse(payload, 200)
                if path == '/api/arm':
                    self.armed = True
                    return FakeResponse({'token': 'esp-tok-1'}, 200)
                if path == '/api/input':
                    mask = int(body or '0', 16)
                    direction = 1 if (mask & 1) else (-1 if (mask & 2) else 0)
                    pos = -100 if (mask & 4) else (100 if (mask & 8) else 0)
                    payload = {
                        'firmware': 'boat_web',
                        'armed': self.armed,
                        'fault': False,
                        'stop_reason': 'boot',
                        'uptime_ms': 12400,
                        'drive': {'direction': direction, 'percent': 100 if direction else 0, 'pwm': 255 if direction else 0, 'stby': self.armed, 'reversing': False},
                        'servo': {'position': pos, 'pulse_us': 1500},
                        'limits': {'min_percent': 70, 'max_percent': 100},
                    }
                    return FakeResponse(payload, 200)
                if path == '/api/stop':
                    self.armed = False
                    return FakeResponse({}, 204)
                raise AssertionError(path)

        opener = FakeBoatWebOpener()
        boat = BoatWebBoat('http://10.175.67.117', opener=opener)
        _, status = boat.request('GET', '/v1/status', None)
        validate_reply('/v1/status', status)
        self.assertEqual((status['state'], status['output'], status['last_seq']), ('stopped', {'throttle_pct': 0, 'steering': 0.0}, None))

        _, arm = boat.request('POST', '/v1/arm', {})
        validate_reply('/v1/arm', arm)
        self.assertEqual(len(arm['session_id']), 32)

        cmd = {'session_id': arm['session_id'], 'seq': 1, 'steering': 0.85, 'throttle_pct': 70}
        _, ack = boat.request('POST', '/v1/control', cmd)
        validate_reply('/v1/control', ack, cmd)
        self.assertEqual(opener.calls[-1][2], '5')  # bit 1 (forward) | bit 4 (left) = 0x5

        code, _ = boat.request('POST', '/v1/stop', {})
        self.assertEqual(code, 204)

    def test_esp32_keepalive_reuses_connection_maps_errors_and_reconnects_once(self):
        from http.server import BaseHTTPRequestHandler, HTTPServer

        accepts = []
        state = {'drop_next_on_req': False, 'error_mode': None}
        mock = MockBoat()

        class KeepAliveServer(HTTPServer):
            def get_request(self):
                conn, addr = super().get_request()
                accepts.append(addr)
                return conn, addr

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, *args):
                pass

            def _handle(self, method):
                length = int(self.headers.get('Content-Length', '0'))
                raw = self.rfile.read(length) if length else b''
                if state['drop_next_on_req']:
                    state['drop_next_on_req'] = False
                    self.connection.close()
                    self.close_connection = True
                    return
                if state['error_mode'] is not None:
                    code, err_code = state['error_mode']
                    state['error_mode'] = None
                    body = json.dumps({'code': err_code, 'debug': 'private'}).encode()
                    self.send_response(code)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                payload = json.loads(raw) if raw else {}
                try:
                    status, reply = mock.request(method, self.path, payload)
                except ApiError as exc:
                    body = json.dumps({'code': exc.code}).encode()
                    self.send_response(exc.status)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                body = b'' if status == 204 else json.dumps(reply).encode()
                self.send_response(status)
                if status != 204:
                    self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                if body:
                    self.wfile.write(body)

            def do_GET(self):
                self._handle('GET')

            def do_POST(self):
                self._handle('POST')

        srv = KeepAliveServer(('127.0.0.1', 0), Handler)
        srv.timeout = 0.5
        t = threading.Thread(target=srv.serve_forever, kwargs={'poll_interval': 0.05}, daemon=True)
        t.start()
        boat = Esp32Boat(f'http://127.0.0.1:{srv.server_port}', 'test-secret', timeout=0.32)
        try:
            self.assertEqual(boat.request('GET', '/v1/status', None)[0], 200)
            arm = boat.request('POST', '/v1/arm', {})[1]
            cmd = {'session_id': arm['session_id'], 'seq': 1, 'steering': 0.25, 'throttle_pct': 70}
            self.assertEqual(boat.request('POST', '/v1/control', cmd)[0], 200)
            self.assertEqual(len(accepts), 1, 'HTTP/1.1 keep-alive should reuse single TCP connection')

            for status_code, code in ((401, 'unauthorized'), (409, 'invalid_session'), (503, 'fault')):
                state['error_mode'] = (status_code, code)
                with self.assertRaises(ApiError) as err:
                    boat.request('GET', '/v1/status', None)
                self.assertEqual((err.exception.status, err.exception.code), (status_code, code))

            state['drop_next_on_req'] = True
            self.assertEqual(boat.request('GET', '/v1/status', None)[0], 200)
            self.assertEqual(len(accepts), 2, 'Should transparently reconnect once when peer closes idle socket')
            self.assertEqual(boat.request('POST', '/v1/stop', {})[0], 204)
            self.assertEqual(len(accepts), 2)
        finally:
            boat.close()
            srv.shutdown()
            srv.server_close()
            mock.close()


class AutopilotTests(unittest.TestCase):
    def test_autopilot_approaches_coasts_and_stops_cleanly_without_overshoot(self):
        from server.autopilot import AutopilotConfig, GuidanceState, compute_marine_guidance

        # Pure guidance curve check: fast boat inside stop zone delays disengage until slowed;
        # outside stop zone with high coastDistM cuts throttle cleanly (DECEL_COAST)
        cfg = AutopilotConfig(stop_dist_m=0.24, drag_tau_s=0.55, latency_s=0.09)
        coast_out = compute_marine_guidance(
            {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0, "vx_mps": 0.22, "vy_mps": 0.0, "pose_source": "camera", "vision_age_ms": 20, "pos_sigma_m": 0.015},
            {"x_m": 0.36, "y_m": 0.0},
            1000.0,
            GuidanceState(),
            cfg,
        )
        # dist=0.36, stop_dist=0.24 => d_rem=0.12; d_coast=0.22*(0.64)=0.141 >= 0.12 - 0.03 => DECEL_COAST!
        self.assertEqual(coast_out["phase"], "DECEL_COAST")
        self.assertEqual(coast_out["throttle_pct"], 0)

        # End-to-end server autopilot loop on Application + MockBoat
        app = Application({"VISIONBOAT_STATIC_TARGET": "1"})
        try:
            now_ms = app.telemetry.clock()
            app.handle("POST", "/api/vision", {"boat": {"x_m": -0.25, "y_m": 0.0, "yaw_deg": 0.0}, "target": {"x_m": 0.25, "y_m": 0.0}, "capture_age_ms": 10})
            status = app.handle("POST", "/api/autopilot/start", {"stop_dist_m": 0.24})[1]
            self.assertTrue(status["active"])
            time.sleep(0.12)
            # Boat has moved far enough that only cruise throttle was applied
            boat_snap = app.boat.snapshot()
            self.assertEqual(boat_snap["state"], "armed")
            self.assertGreaterEqual(boat_snap["output"]["throttle_pct"], 70)

            # Now simulate arrival within 0.24m standoff at near-zero speed -> autopilot disarms & stops cleanly!
            app.handle("POST", "/api/vision", {"boat": {"x_m": 0.02, "y_m": 0.0, "yaw_deg": 0.0}, "target": {"x_m": 0.25, "y_m": 0.0}, "capture_age_ms": 10})
            time.sleep(0.08)
            app.handle("POST", "/api/vision", {"boat": {"x_m": 0.02, "y_m": 0.0, "yaw_deg": 0.0}, "target": {"x_m": 0.25, "y_m": 0.0}, "capture_age_ms": 10})
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                ap_snap = app.handle("GET", "/api/autopilot/status")[1]
                if not ap_snap["active"]:
                    break
                app.handle("POST", "/api/vision", {"boat": {"x_m": 0.02, "y_m": 0.0, "yaw_deg": 0.0}, "target": {"x_m": 0.25, "y_m": 0.0}, "capture_age_ms": 10})
                time.sleep(0.05)

            ap_final = app.handle("GET", "/api/autopilot/status")[1]
            self.assertFalse(ap_final["active"])
            self.assertEqual(ap_final["phase"], "ARRIVED")
            self.assertEqual(app.boat.snapshot()["state"], "stopped")
            self.assertEqual(app.boat.snapshot()["output"]["throttle_pct"], 0)
        finally:
            app.close()

    def test_identify_drag_tau_from_coasting_telemetry_and_arrive_hold_stability(self):
        import math
        from server.autopilot import AutopilotConfig, GuidanceState, compute_marine_guidance

        app = Application({"VISIONBOAT_STATIC_TARGET": "1"})
        try:
            # Inject exponential coasting decay v(t) = 0.45 * exp(-t / 0.60)
            for k in range(15):
                dt_s = k * 0.06
                app.telemetry.states.append({
                    "t_ms": 1000.0 + dt_s * 1000.0,
                    "speed_mps": 0.45 * math.exp(-dt_s / 0.60),
                    "throttle_pct": 0,
                    "source": "camera",
                })
            status, body = app.handle("GET", "/api/autopilot/identify_drag")
            self.assertEqual(status, 200)
            self.assertIsNotNone(body["estimated_drag_tau_s"])
            self.assertAlmostEqual(body["estimated_drag_tau_s"], 0.60, delta=0.05)
            self.assertIsNotNone(body["r_squared"])
            self.assertGreater(body["r_squared"], 0.98)
            self.assertGreaterEqual(body["segments_used"], 1)
        finally:
            app.close()

        # Verify arrive_hold_ms=350 requires calm rest stability before ARRIVED disengage
        cfg = AutopilotConfig(stop_dist_m=0.24, arrive_hold_ms=350.0, arrive_max_speed_mps=0.05)
        boat = {
            "x_m": 0.05,
            "y_m": 0.0,
            "yaw_deg": 0.0,
            "vx_mps": 0.01,
            "vy_mps": 0.0,
            "pose_source": "camera",
            "vision_age_ms": 20,
            "pos_sigma_m": 0.015,
        }
        target = {"x_m": 0.25, "y_m": 0.0}

        out0 = compute_marine_guidance(boat, target, 1000.0, GuidanceState(), cfg)
        self.assertEqual(out0["phase"], "DECEL_COAST")
        self.assertFalse(out0["should_disengage"])
        self.assertEqual(out0["throttle_pct"], 0)

        out1 = compute_marine_guidance(boat, target, 1200.0, out0["next_state"], cfg)
        self.assertEqual(out1["phase"], "DECEL_COAST")
        self.assertFalse(out1["should_disengage"])

        out2 = compute_marine_guidance(boat, target, 1380.0, out1["next_state"], cfg)
        self.assertEqual(out2["phase"], "ARRIVED")
        self.assertTrue(out2["should_disengage"])
        self.assertEqual(out2["throttle_pct"], 0)


if __name__ == '__main__':
    unittest.main()
