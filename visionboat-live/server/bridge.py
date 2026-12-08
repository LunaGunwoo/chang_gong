#!/usr/bin/env python3
"""Loopback API bridge for the visionboat UI; default mode is hardware-free mock.

Run from the project root: python3 -m server.bridge
Set BOAT_API_MODE=esp32, BOAT_API_URL and BOAT_API_KEY only in the server process
for the real boat. PANTILT_MODE=local uses the HAT attached to the Pi.
No camera, remote connection or actuator is opened on server startup.
"""
from dataclasses import asdict
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import argparse
import json
import math
import os
import re
import secrets
import signal
import socket
import sys
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

if __package__:
    from .autopilot import MarineAutopilot, estimate_drag_tau_from_history
    from .dataset_logger import StateDatasetLogger
    from .pantilt_bridge import PiBridge
    from .telemetry import CsvAttachment, DriveTelemetry, monotonic_ms
else:
    from autopilot import MarineAutopilot, estimate_drag_tau_from_history
    from dataset_logger import StateDatasetLogger
    from pantilt_bridge import PiBridge
    from telemetry import CsvAttachment, DriveTelemetry, monotonic_ms

MAX_BODY = 4096
MAX_REPLY = 65536
SESSION_PATTERN = re.compile(r'^[0-9a-f]{32}$')
ERROR_MESSAGES = {
    'invalid_command': '요청 필드 또는 출력 범위가 올바르지 않습니다.',
    'reverse_not_supported': '이 장치는 후진 지원을 알리지 않았습니다.',
    'direction_change_requires_neutral': '추력을 0으로 설정하고 중립 대기 시간이 지난 뒤 방향을 바꾸세요.',
    'unauthorized': '장치 API 인증을 확인하세요.',
    'invalid_session': '세션이 만료되었습니다. 다시 시작하세요.',
    'stale_seq': '이미 처리한 명령 순서입니다.',
    'already_armed': '이미 열린 주행 세션이 있습니다.',
    'fault': '장치 출력 상태를 확인하세요.',
    'unavailable': '장치 응답을 확인할 수 없습니다.',
    'not_configured': '서버의 장치 연결 설정이 필요합니다.',
    'forbidden': '허용된 로컬 관제 화면에서 요청하세요.',
    'not_found': '지원하지 않는 API입니다.',
}


class ApiError(Exception):
    def __init__(self, status, code):
        super().__init__(code)
        self.status, self.code = status, code


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def validate_command(payload):
    if not isinstance(payload, dict) or set(payload) != {'session_id', 'seq', 'steering', 'throttle_pct'}:
        raise ApiError(400, 'invalid_command')
    if not isinstance(payload['session_id'], str) or not SESSION_PATTERN.fullmatch(payload['session_id']):
        raise ApiError(400, 'invalid_command')
    if type(payload['seq']) is not int or not 1 <= payload['seq'] <= 4294967295:
        raise ApiError(400, 'invalid_command')
    if not finite(payload['steering']) or not -1 <= payload['steering'] <= 1:
        raise ApiError(400, 'invalid_command')
    if type(payload['throttle_pct']) is not int or not -100 <= payload['throttle_pct'] <= 100:
        raise ApiError(400, 'invalid_command')


def require_empty(payload):
    if payload != {}:
        raise ApiError(400, 'invalid_command')


class DirectionGuard:
    """Remember motor direction across sessions; repeated zero cannot restart neutral time."""
    def __init__(self):
        self.direction = 0
        self.throttle = 0
        self.neutral_since = time.monotonic()

    def check(self, throttle, delay_ms):
        direction = (throttle > 0) - (throttle < 0)
        if direction and self.direction and direction != self.direction:
            if self.throttle or self.neutral_since is None or (time.monotonic() - self.neutral_since) * 1000 < delay_ms:
                raise ApiError(409, 'direction_change_requires_neutral')

    def applied(self, throttle):
        if throttle:
            self.direction = 1 if throttle > 0 else -1
            self.neutral_since = None
        elif self.throttle or self.neutral_since is None:
            self.neutral_since = time.monotonic()
        self.throttle = throttle


class MockBoat:
    """Contract mock with a watchdog thread independent of all HTTP requests."""
    def __init__(self, watchdog_ms=500, reverse_supported=True, direction_change_delay_ms=300):
        self.watchdog_ms = watchdog_ms
        self.reverse_supported = reverse_supported
        self.direction_change_delay_ms = direction_change_delay_ms
        self.direction_guard = DirectionGuard()
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.state, self.reason, self.session = 'stopped', 'boot', None
        self.last_seq = None
        self.steering, self.throttle = 0.0, 0
        self.connected = True
        self.deadline = None
        self.done = threading.Event()
        self.worker = threading.Thread(target=self._watchdog, daemon=True)
        self.worker.start()

    def _halt(self, reason):
        self.state, self.reason, self.session = 'stopped', reason, None
        self.last_seq, self.deadline = None, None
        self.steering, self.throttle = 0.0, 0
        self.direction_guard.applied(0)

    def _watchdog(self):
        while not self.done.wait(0.01):
            with self.lock:
                if self.deadline is not None and time.monotonic() >= self.deadline:
                    self._halt('watchdog_timeout')

    def snapshot(self):
        with self.lock:
            limits = {'min_throttle_pct': 70, 'max_throttle_pct': 100, 'watchdog_ms': self.watchdog_ms}
            if self.reverse_supported:
                limits.update(reverse_supported=True, min_reverse_throttle_pct=30, max_reverse_throttle_pct=100, direction_change_delay_ms=self.direction_change_delay_ms)
            return {
                **({'api_version': '0.3.0'} if self.reverse_supported else {}),
                'state': self.state, 'stop_reason': self.reason,
                'uptime_ms': int((time.monotonic() - self.started) * 1000),
                'last_seq': self.last_seq,
                'output': {'steering': self.steering, 'throttle_pct': self.throttle},
                'limits': limits,
                'imu': {'sample_age_ms': 0, 'accel_mps2': {'x': 0.0, 'y': 0.0, 'z': 9.81},
                        'gyro_dps': {'x': 0.0, 'y': 0.0, 'z': self.steering * self.throttle / 25},
                        'mag_ut': {'x': 21.0, 'y': -4.0, 'z': 42.0}, 'mag_sample_age_ms': 0},
            }

    def set_link(self, connected):
        if type(connected) is not bool:
            raise ApiError(400, 'invalid_command')
        with self.lock:
            self.connected = connected
            if not connected:
                self._halt('wifi_lost')

    def request(self, method, path, payload):
        with self.lock:
            if self.deadline is not None and time.monotonic() >= self.deadline:
                self._halt('watchdog_timeout')
            if not self.connected:
                raise ApiError(503, 'unavailable')
            if method == 'GET' and path == '/v1/status':
                return 200, self.snapshot()
            if method == 'POST' and path == '/v1/arm':
                require_empty(payload)
                if self.state == 'armed':
                    raise ApiError(409, 'already_armed')
                self.state, self.reason = 'armed', None
                self.session = secrets.token_hex(16)
                self.last_seq = None
                self.steering, self.throttle = 0.0, 0
                self.direction_guard.applied(0)
                self.deadline = time.monotonic() + self.watchdog_ms / 1000
                return 200, {'session_id': self.session, 'watchdog_ms': self.watchdog_ms}
            if method == 'POST' and path == '/v1/control':
                validate_command(payload)
                if self.state != 'armed' or payload['session_id'] != self.session:
                    raise ApiError(409, 'invalid_session')
                if self.last_seq is not None and payload['seq'] <= self.last_seq:
                    raise ApiError(409, 'stale_seq')
                throttle = payload['throttle_pct']
                if throttle < 0 and not self.reverse_supported:
                    raise ApiError(400, 'reverse_not_supported')
                if 0 < throttle < 70 or -30 < throttle < 0:
                    raise ApiError(400, 'invalid_command')
                self.direction_guard.check(throttle, self.direction_change_delay_ms)
                self.last_seq = payload['seq']
                self.steering, self.throttle = float(payload['steering']), payload['throttle_pct']
                self.direction_guard.applied(self.throttle)
                self.deadline = time.monotonic() + self.watchdog_ms / 1000
                return 200, {'seq': self.last_seq, 'output': {'steering': self.steering, 'throttle_pct': self.throttle}}
            if method == 'POST' and path == '/v1/stop':
                require_empty(payload)
                if self.state == 'armed':
                    self._halt('requested')
                return 204, None
            raise ApiError(404, 'not_found')

    def close(self):
        self.done.set()
        self.worker.join(timeout=1)
        with self.lock:
            self._halt('requested')


def _integer(value, minimum=0, maximum=None):
    return type(value) is int and value >= minimum and (maximum is None or value <= maximum)


def _axes(value):
    return isinstance(value, dict) and set(value) == {'x', 'y', 'z'} and all(finite(v) for v in value.values())


def _output(value):
    return isinstance(value, dict) and set(value) == {'steering', 'throttle_pct'} and finite(value['steering']) and -1 <= value['steering'] <= 1 and _integer(value['throttle_pct'], -100, 100)


def validate_reply(path, body, command=None):
    """Reject extra upstream fields so debug payloads or credentials cannot leak."""
    valid = False
    if path == '/v1/arm':
        valid = (set(body) == {'session_id', 'watchdog_ms'} and isinstance(body['session_id'], str)
                 and SESSION_PATTERN.fullmatch(body['session_id']) and _integer(body['watchdog_ms'], 1))
    elif path == '/v1/control':
        valid = (set(body) == {'seq', 'output'} and _integer(body['seq'], 1, 4294967295)
                 and _output(body['output']) and body['seq'] == command['seq']
                 and body['output'] == {'steering': command['steering'], 'throttle_pct': command['throttle_pct']})
    elif path == '/v1/status':
        expected = {'state', 'stop_reason', 'uptime_ms', 'last_seq', 'output', 'limits', 'imu'}
        limits, imu = body.get('limits'), body.get('imu')
        base_limits = {'min_throttle_pct', 'max_throttle_pct', 'watchdog_ms'}
        reverse_limits = {'reverse_supported', 'min_reverse_throttle_pct', 'max_reverse_throttle_pct', 'direction_change_delay_ms'}
        limits_ok = (isinstance(limits, dict) and base_limits <= set(limits) <= base_limits | reverse_limits
                     and _integer(limits['min_throttle_pct'], 1, 100) and _integer(limits['max_throttle_pct'], 1, 100)
                     and limits['min_throttle_pct'] <= limits['max_throttle_pct'] and _integer(limits['watchdog_ms'], 1))
        if limits_ok and 'reverse_supported' in limits:
            limits_ok = type(limits['reverse_supported']) is bool
        for field in ('min_reverse_throttle_pct', 'max_reverse_throttle_pct'):
            if limits_ok and field in limits:
                limits_ok = _integer(limits[field], 1, 100)
        if limits_ok and {'min_reverse_throttle_pct', 'max_reverse_throttle_pct'} <= set(limits):
            limits_ok = limits['min_reverse_throttle_pct'] <= limits['max_reverse_throttle_pct']
        if limits_ok and 'direction_change_delay_ms' in limits:
            limits_ok = _integer(limits['direction_change_delay_ms'])
        if limits_ok and limits.get('reverse_supported') is True:
            limits_ok = body.get('api_version') == '0.3.0' and reverse_limits <= set(limits)
        imu_ok = imu is None
        if isinstance(imu, dict):
            required = {'sample_age_ms', 'accel_mps2', 'gyro_dps'}
            optional = {'mag_ut', 'mag_sample_age_ms'}
            imu_ok = (required <= set(imu) <= required | optional and _integer(imu.get('sample_age_ms'))
                      and _axes(imu.get('accel_mps2')) and _axes(imu.get('gyro_dps'))
                      and (('mag_ut' in imu) == ('mag_sample_age_ms' in imu))
                      and ('mag_ut' not in imu or (_axes(imu['mag_ut']) and _integer(imu['mag_sample_age_ms']))))
        valid = (expected <= set(body) <= expected | {'api_version'}
                 and ('api_version' not in body or body['api_version'] in ('0.2.0', '0.3.0')) and body['state'] in ('stopped', 'armed', 'fault')
                 and body['stop_reason'] in ('boot', 'requested', 'watchdog_timeout', 'wifi_lost', 'fault', None)
                 and _integer(body['uptime_ms']) and (body['last_seq'] is None or _integer(body['last_seq'], 1, 4294967295))
                 and (body['output'] is None or _output(body['output'])) and limits_ok and imu_ok)
        if valid and body['output'] is not None and body['output']['throttle_pct'] < 0:
            valid = body.get('api_version') == '0.3.0' and limits.get('reverse_supported') is True
    if not valid:
        raise ApiError(502, 'unavailable')
    return body


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class _NoDelayHTTPConnection(http.client.HTTPConnection):
    def connect(self):
        super().connect()
        if self.sock is not None:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


class _NoDelayHTTPSConnection(http.client.HTTPSConnection):
    def connect(self):
        super().connect()
        if self.sock is not None:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


class Esp32Boat:
    def __init__(self, url, key, timeout=0.32, opener=None):
        parsed = urlsplit(url)
        if parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username or parsed.password or parsed.query or parsed.fragment or parsed.path not in ('', '/'):
            raise ValueError('BOAT_API_URL must be an HTTP(S) origin')
        if not key or any(c in key for c in '\r\n'):
            raise ValueError('BOAT_API_KEY is required')
        if not 0.05 <= timeout <= 2:
            raise ValueError('API timeout must be between 0.05 and 2 seconds')
        self.url, self._key, self.timeout = url.rstrip('/'), key, timeout
        self._scheme = parsed.scheme
        self._host = parsed.hostname
        self._port = parsed.port or (443 if parsed.scheme == 'https' else 80)
        self._conn = None
        self.opener = opener
        self.lock = threading.Lock()
        self.last_status = None
        self.direction_guard = DirectionGuard()

    def _reset_conn(self):
        if self._conn is not None:
            try:
                self._conn.close()
            except OSError:
                pass
            self._conn = None

    def _get_conn(self):
        if self._conn is not None:
            return self._conn, True
        cls = _NoDelayHTTPSConnection if self._scheme == 'https' else _NoDelayHTTPConnection
        self._conn = cls(self._host, self._port, timeout=self.timeout)
        return self._conn, False

    @staticmethod
    def _raise_http_error(status_code, raw):
        allowed = {400: 'invalid_command', 401: 'unauthorized', 409: 'invalid_session', 503: 'fault'}
        code = allowed.get(status_code, 'unavailable')
        allowed_codes = {
            400: {'invalid_command', 'reverse_not_supported'}, 401: {'unauthorized'},
            409: {'invalid_session', 'stale_seq', 'already_armed', 'direction_change_requires_neutral'}, 503: {'fault'},
        }
        try:
            detail = json.loads(raw) if len(raw) <= MAX_REPLY else None
            if isinstance(detail, dict) and detail.get('code') in allowed_codes.get(status_code, set()):
                code = detail['code']
        except (ValueError, TypeError, UnicodeDecodeError):
            pass
        # Preserve only a known error code; never return upstream debug text or headers.
        raise ApiError(status_code if status_code in allowed else 502, code) from None

    def _send_keepalive(self, method, path, data, headers):
        ka_headers = {**headers, 'Connection': 'keep-alive'}
        for attempt in range(2):
            conn, reused = self._get_conn()
            try:
                conn.request(method, path, body=data, headers=ka_headers)
                resp = conn.getresponse()
                raw = resp.read(MAX_REPLY + 1)
                if resp.will_close:
                    self._reset_conn()
                return resp.status, raw
            except (http.client.RemoteDisconnected, http.client.BadStatusLine, BrokenPipeError, ConnectionResetError):
                self._reset_conn()
                if reused and attempt == 0:
                    continue
                raise ApiError(502, 'unavailable') from None
            except (http.client.HTTPException, OSError, TimeoutError):
                self._reset_conn()
                raise ApiError(502, 'unavailable') from None
        raise ApiError(502, 'unavailable')

    def request(self, method, path, payload):
        if (method, path) not in {('GET', '/v1/status'), ('POST', '/v1/arm'), ('POST', '/v1/control'), ('POST', '/v1/stop')}:
            raise ApiError(404, 'not_found')
        if path == '/v1/control':
            validate_command(payload)
        elif method == 'POST':
            require_empty(payload)
        data = None if method == 'GET' else (json.dumps(payload, allow_nan=False).encode() if payload else b'')
        headers = {
            'Authorization': 'Bearer ' + self._key, 'Accept': 'application/json', 'Content-Type': 'application/json', 'Cache-Control': 'no-store',
        }
        with self.lock:
            if path == '/v1/control':
                throttle = payload['throttle_pct']
                limits = self.last_status['limits'] if self.last_status else None
                reverse = self.last_status and self.last_status.get('api_version') == '0.3.0' and limits.get('reverse_supported') is True
                if throttle < 0:
                    if not reverse:
                        raise ApiError(400, 'reverse_not_supported')
                    if not limits['min_reverse_throttle_pct'] <= -throttle <= limits['max_reverse_throttle_pct']:
                        raise ApiError(400, 'invalid_command')
                if limits and throttle > 0 and not limits['min_throttle_pct'] <= throttle <= limits['max_throttle_pct']:
                    raise ApiError(400, 'invalid_command')
                self.direction_guard.check(throttle, limits.get('direction_change_delay_ms', 0) if limits else 0)
            if self.opener is not None:
                request = Request(self.url + path, method=method, data=data, headers=headers)
                try:
                    with self.opener.open(request, timeout=self.timeout) as response:
                        status_code = response.status
                        raw = b'' if status_code == 204 else response.read(MAX_REPLY + 1)
                except HTTPError as exc:
                    try:
                        raw = exc.read(MAX_REPLY + 1)
                    except OSError:
                        raw = b''
                    finally:
                        exc.close()
                    self._raise_http_error(exc.code, raw)
                except (URLError, OSError, ValueError, TypeError):
                    raise ApiError(502, 'unavailable') from None
            else:
                status_code, raw = self._send_keepalive(method, path, data, headers)
                if status_code >= 400:
                    self._raise_http_error(status_code, raw)

            expected = 204 if path == '/v1/stop' else 200
            if status_code != expected:
                if self.opener is None:
                    self._reset_conn()
                raise ApiError(502, 'unavailable')
            if expected == 204:
                self.direction_guard.applied(0)
                return 204, None
            if len(raw) > MAX_REPLY:
                if self.opener is None:
                    self._reset_conn()
                raise ApiError(502, 'unavailable')
            try:
                body = json.loads(raw, parse_constant=lambda _: (_ for _ in ()).throw(ValueError()))
            except (ValueError, TypeError, UnicodeDecodeError):
                if self.opener is None:
                    self._reset_conn()
                raise ApiError(502, 'unavailable') from None
            if not isinstance(body, dict):
                raise ApiError(502, 'unavailable')
            validate_reply(path, body, payload)
            if path == '/v1/status':
                self.last_status = body
                if body['output'] is not None:
                    self.direction_guard.applied(body['output']['throttle_pct'])
            elif path == '/v1/arm':
                self.direction_guard.applied(0)
            elif path == '/v1/control':
                self.direction_guard.applied(body['output']['throttle_pct'])
            return expected, body

    def close(self):
        with self.lock:
            self._reset_conn()


class BoatWebBoat:
    """Adapter for ESP32 `boat_web` firmware (/api/status, /api/arm, /api/input, /api/stop)."""

    _STOP_REASONS = {
        'boot': 'boot',
        'operator': 'requested',
        'timeout': 'watchdog_timeout',
        'wifi_lost': 'wifi_lost',
        'pwm_fault': 'fault',
    }

    def __init__(self, url, timeout=0.8, opener=None):
        parsed = urlsplit(url)
        if parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username or parsed.password or parsed.query or parsed.fragment or parsed.path not in ('', '/'):
            raise ValueError('BOAT_API_URL must be an HTTP(S) origin')
        self.url = url.rstrip('/')
        self.timeout = timeout
        self.opener = opener or build_opener(ProxyHandler({}), NoRedirect())
        self.lock = threading.Lock()
        self.token = None
        self.session_id = None
        self.last_seq = None
        self.last_status = None

    def _call(self, method, path, body=None, use_token=False):
        headers = {'Accept': 'application/json', 'Cache-Control': 'no-store'}
        if method == 'POST':
            headers['X-Boat-Control'] = '1'
        if use_token and self.token:
            headers['X-Boat-Session'] = self.token
        if body is None:
            data = b'' if method == 'POST' else None
        else:
            data = body.encode('utf-8') if isinstance(body, str) else body
        req = Request(self.url + path, method=method, data=data, headers=headers)
        try:
            with self.opener.open(req, timeout=self.timeout) as resp:
                if resp.status == 204:
                    return 204, None
                raw = resp.read(MAX_REPLY + 1)
                if len(raw) > MAX_REPLY:
                    raise ApiError(502, 'unavailable')
                return resp.status, json.loads(raw) if raw else {}
        except HTTPError as exc:
            exc.close()
            sys.stderr.write(f'[boat_web] {method} {path} -> HTTP {exc.code}\n')
            if exc.code == 403:
                raise ApiError(403, 'forbidden') from None
            if exc.code == 409:
                raise ApiError(409, 'already_armed' if path == '/api/arm' else 'invalid_session') from None
            if exc.code == 503:
                raise ApiError(503, 'fault') from None
            raise ApiError(502, 'unavailable') from None
        except (URLError, OSError, ValueError, TypeError) as exc:
            sys.stderr.write(f'[boat_web] {method} {path} failed: {exc}\n')
            raise ApiError(502, 'unavailable') from None

    @classmethod
    def _to_v1_status(cls, raw, seq=None):
        drive = raw.get('drive') or {}
        servo = raw.get('servo') or {}
        limits = raw.get('limits') or {}
        min_pct = max(1, min(100, int(limits.get('min_percent', 70))))
        max_pct = max(min_pct, min(100, int(limits.get('max_percent', 100))))
        direction = int(drive.get('direction', 0))
        pct = max(0, min(100, int(drive.get('percent', 0))))
        signed_pct = pct if direction > 0 else (-pct if direction < 0 else 0)
        pos = float(servo.get('position', 0))
        steering = round(max(-1.0, min(1.0, -pos / 100.0)), 4)
        armed = bool(raw.get('armed'))
        fault = bool(raw.get('fault'))
        state = 'fault' if fault else ('armed' if armed else 'stopped')
        if armed:
            stop_reason = None
        elif fault:
            stop_reason = 'fault'
        else:
            stop_reason = cls._STOP_REASONS.get(raw.get('stop_reason'), 'boot')
        output = None if fault else (
            {'throttle_pct': signed_pct, 'steering': steering}
            if armed else {'throttle_pct': 0, 'steering': 0.0}
        )
        return {
            'api_version': '0.3.0',
            'state': state,
            'stop_reason': stop_reason,
            'uptime_ms': max(0, int(raw.get('uptime_ms', 0))),
            'last_seq': seq if (armed and seq is not None and seq >= 1) else None,
            'output': output,
            'limits': {
                'min_throttle_pct': min_pct,
                'max_throttle_pct': max_pct,
                'reverse_supported': True,
                'min_reverse_throttle_pct': min_pct,
                'max_reverse_throttle_pct': max_pct,
                'direction_change_delay_ms': 150,
                'watchdog_ms': 400,
            },
            'imu': None,
        }

    def request(self, method, path, payload):
        if (method, path) not in {('GET', '/v1/status'), ('POST', '/v1/arm'), ('POST', '/v1/control'), ('POST', '/v1/stop')}:
            raise ApiError(404, 'not_found')
        if path == '/v1/control':
            validate_command(payload)
        elif method == 'POST':
            require_empty(payload)
        with self.lock:
            if path == '/v1/status':
                _, raw = self._call('GET', '/api/status')
                if not raw.get('armed'):
                    self.token = None
                    self.session_id = None
                    self.last_seq = None
                self.last_status = self._to_v1_status(raw, self.last_seq)
                return 200, self.last_status
            if path == '/v1/arm':
                _, reply = self._call('POST', '/api/arm')
                token = reply.get('token')
                if not token:
                    raise ApiError(502, 'unavailable')
                self.token = str(token)
                self.session_id = secrets.token_hex(16)
                self.last_seq = None
                _, raw = self._call('POST', '/api/input', body='0', use_token=True)
                self.last_status = self._to_v1_status(raw, self.last_seq)
                return 200, {'session_id': self.session_id, 'watchdog_ms': 400}
            if path == '/v1/control':
                if not self.token or payload['session_id'] != self.session_id:
                    raise ApiError(409, 'invalid_session')
                if self.last_seq is not None and payload['seq'] <= self.last_seq:
                    raise ApiError(409, 'stale_seq')
                throttle = int(payload['throttle_pct'])
                steering = float(payload['steering'])
                mask = 0
                if throttle > 0:
                    mask |= 1
                elif throttle < 0:
                    mask |= 2
                if steering > 0.05:
                    mask |= 4
                elif steering < -0.05:
                    mask |= 8
                _, raw = self._call('POST', '/api/input', body=format(mask, 'x'), use_token=True)
                self.last_seq = int(payload['seq'])
                self.last_status = self._to_v1_status(raw, self.last_seq)
                return 200, {'seq': self.last_seq, 'output': {'steering': steering, 'throttle_pct': throttle}}
            if path == '/v1/stop':
                if self.token:
                    try:
                        self._call('POST', '/api/stop', use_token=True)
                    except ApiError:
                        pass
                self.token = None
                self.session_id = None
                self.last_seq = None
                return 204, None

    def close(self):
        return None


class PanTilt:
    def __init__(self, mode='mock', environ=None):
        self.mode = mode
        self.lock = threading.RLock()
        self.driver = PiBridge(environ, local=mode == 'local') if mode in ('pi', 'local') else None
        self.session = None
        self.pan, self.tilt = 90.0, 90.0
        self.limits = {'pan_min_deg': 65.0, 'pan_max_deg': 135.0, 'tilt_min_deg': 0.0, 'tilt_max_deg': 180.0}
        if self.driver:
            self.limits = asdict(self.driver.limits)

    def status(self):
        with self.lock:
            values = self.driver.status() if self.driver else {'connected': self.session is not None, 'pan_deg': self.pan, 'tilt_deg': self.tilt}
            return {**values, 'limits': self.limits.copy(), 'feedback': 'commanded', 'mode': self.mode}

    def request(self, method, path, payload):
        with self.lock:
            if method == 'GET' and path == 'status':
                return 200, self.status()
            if method != 'POST':
                raise ApiError(404, 'not_found')
            if path == 'connect':
                require_empty(payload)
                self.session = self.driver.connect() if self.driver else secrets.token_urlsafe(24)
                return 200, {**self.status(), 'session': self.session}
            if path == 'set':
                if not isinstance(payload, dict) or set(payload) != {'session', 'pan_deg', 'tilt_deg'}:
                    raise ApiError(400, 'invalid_command')
                if not self.session or payload['session'] != self.session:
                    raise ApiError(409, 'invalid_session')
                pan, tilt = payload['pan_deg'], payload['tilt_deg']
                if not finite(pan) or not finite(tilt) or not self.limits['pan_min_deg'] <= pan <= self.limits['pan_max_deg'] or not self.limits['tilt_min_deg'] <= tilt <= self.limits['tilt_max_deg']:
                    raise ApiError(400, 'invalid_command')
                if self.driver:
                    self.driver.set_position(self.session, pan, tilt)
                self.pan, self.tilt = float(pan), float(tilt)
                return 200, self.status()
            if path == 'release':
                if not isinstance(payload, dict) or not set(payload) <= {'session'}:
                    raise ApiError(400, 'invalid_command')
                if 'session' in payload and payload['session'] is not None and payload['session'] != self.session:
                    raise ApiError(409, 'invalid_session')
                if self.driver:
                    self.driver.release(self.session)
                self.session = None
                return 200, self.status()
            raise ApiError(404, 'not_found')

    def close(self):
        if self.driver:
            self.driver.close()


class VisionObservations:
    """Latest laptop observation, expired on the Pi's monotonic clock."""
    max_age_ms = 1000

    def __init__(self):
        self._sample = None
        self._lock = threading.Lock()

    @staticmethod
    def _point(value, *, boat):
        if value is None:
            return None
        fields = {'x_m', 'y_m', 'yaw_deg'} if boat else {'x_m', 'y_m'}
        if not isinstance(value, dict) or set(value) != fields or not all(map(finite, value.values())):
            raise ApiError(400, 'invalid_command')
        if abs(value['x_m']) > 1000 or abs(value['y_m']) > 1000 or (boat and not -180 <= value['yaw_deg'] <= 180):
            raise ApiError(400, 'invalid_command')
        return value.copy()

    def publish(self, payload):
        if not isinstance(payload, dict) or set(payload) != {'boat', 'target', 'capture_age_ms'}:
            raise ApiError(400, 'invalid_command')
        age = payload['capture_age_ms']
        if not finite(age) or not 0 <= age <= 60_000:
            raise ApiError(400, 'invalid_command')
        sample = {'boat': self._point(payload['boat'], boat=True),
                  'target': self._point(payload['target'], boat=False), 'capture_age_ms': age}
        with self._lock:
            self._sample = (monotonic_ms(), sample)
            return self._sample

    def status(self):
        with self._lock:
            sample = self._sample
        if sample is None:
            return {'fresh': False, 'age_ms': None, 'observation': None}
        received_at, observation = sample
        age = int(monotonic_ms() - received_at + observation['capture_age_ms'])
        fresh = age < self.max_age_ms
        return {'fresh': fresh, 'age_ms': age, 'observation': observation if fresh else None}


class Application:
    def __init__(self, environ=None):
        env = os.environ if environ is None else environ
        raw_mode = env.get('BOAT_API_MODE', 'mock')
        self.pantilt_mode = env.get('PANTILT_MODE', 'mock')
        if raw_mode not in ('mock', 'esp32', 'boat_web') or self.pantilt_mode not in ('mock', 'pi', 'local'):
            raise ValueError('select a supported backend mode')
        self.mode = 'mock' if raw_mode == 'mock' else 'esp32'
        if raw_mode == 'mock':
            self.configured = True
            self.boat = MockBoat()
        elif raw_mode == 'boat_web' or (raw_mode == 'esp32' and env.get('BOAT_API_URL') and not env.get('BOAT_API_KEY')):
            self.configured = bool(env.get('BOAT_API_URL'))
            self.boat = BoatWebBoat(env['BOAT_API_URL']) if self.configured else None
        else:
            self.configured = bool(env.get('BOAT_API_URL') and env.get('BOAT_API_KEY'))
            self.boat = Esp32Boat(env['BOAT_API_URL'], env['BOAT_API_KEY']) if self.configured else None
        self.pan = PanTilt(self.pantilt_mode, env)
        self.vision = VisionObservations()
        self.boat_lock = threading.Lock()
        origins = env.get('FRONTEND_ORIGINS', 'http://127.0.0.1:3000,http://localhost:3000,http://127.0.0.1:5173,http://localhost:5173,http://127.0.0.1:4173,http://localhost:4173')
        self.origins = set(origins.split(','))
        for origin in self.origins:
            parsed = urlsplit(origin)
            if parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost') or parsed.path or parsed.query or parsed.fragment or parsed.username:
                raise ValueError('FRONTEND_ORIGINS must contain loopback HTTP origins')
        self.telemetry = DriveTelemetry(self.mode, env)
        self.dataset = StateDatasetLogger(env.get('VISIONBOAT_LOG_DIR'), self.telemetry.run_id, self.mode)
        self.autopilot = MarineAutopilot(self)

    @staticmethod
    def _api_error(status, code):
        return ApiError(status, code)

    def handle(self, method, path, payload=None):
        if method == 'GET' and path == '/api/health':
            return 200, {'status': 'ok'}
        if path == '/api/vision':
            if method == 'POST':
                received_ms, observation = self.vision.publish(payload)
                self.telemetry.on_vision(observation, received_ms)
                return 204, None
            if method == 'GET':
                return 200, self.vision.status()
        if method == 'GET':
            if path == '/api/telemetry':
                return 200, self.telemetry.snapshot()
            if path == '/api/dataset/status':
                return 200, self.dataset.status()
            if path in ('/api/telemetry.csv', '/api/transitions.csv'):
                return 200, self.telemetry.csv(path.removeprefix('/api/').removesuffix('.csv'))
        if method == 'GET' and path == '/api/autopilot/status':
            return 200, self.autopilot.snapshot()
        if method == 'GET' and path == '/api/autopilot/identify_drag':
            with self.telemetry.lock:
                rows = list(self.telemetry.states)
            return 200, estimate_drag_tau_from_history(rows)
        if method == 'POST' and path == '/api/autopilot/start':
            return 200, self.autopilot.start(payload or {})
        if method == 'POST' and path == '/api/autopilot/stop':
            return 200, self.autopilot.stop()
        if method == 'GET' and path == '/api/connection':
            return 200, {'mode': self.mode, 'configured': self.configured, 'pantilt_mode': self.pantilt_mode, 'pantilt_configured': True}
        if path.startswith('/api/boat/'):
            if self.boat is None:
                raise ApiError(503, 'not_configured')
            return self.boat_request(method, path.removeprefix('/api/boat/'), payload)
        if path.startswith('/api/pantilt/'):
            try:
                return self.pan.request(method, path.removeprefix('/api/pantilt/'), payload)
            except PermissionError:
                raise ApiError(409, 'invalid_session') from None
            except (OSError, ValueError, RuntimeError):
                raise ApiError(503, 'unavailable') from None
        if method == 'POST' and path == '/api/mock/link' and self.mode == 'mock':
            if not isinstance(payload, dict) or set(payload) != {'connected'}:
                raise ApiError(400, 'invalid_command')
            with self.boat_lock:
                self.boat.set_link(payload['connected'])
                if not payload['connected']:
                    self.telemetry.on_link_loss()
            return 200, {'connected': payload['connected']}
        raise ApiError(404, 'not_found')

    def _record_current_state(self, event, *, t_ms, seq=None, cmd=None, ack_output=None, boat_state=None, stop_reason=None):
        snap = self.telemetry.snapshot()
        pose = snap.get('pose') or {}
        target = snap.get('target') or {}
        imu_fields = self.telemetry.latest_imu_fields(t_ms)
        with self.telemetry.lock:
            episode = self.telemetry.episode
        row = {
            't_ms': round(t_ms, 2),
            'episode': episode,
            'event': event,
            'seq': seq,
            'cmd_steering': cmd.get('steering') if isinstance(cmd, dict) else None,
            'cmd_throttle_pct': cmd.get('throttle_pct') if isinstance(cmd, dict) else None,
            'ack_steering': ack_output.get('steering') if isinstance(ack_output, dict) else None,
            'ack_throttle_pct': ack_output.get('throttle_pct') if isinstance(ack_output, dict) else None,
            'boat_state': boat_state,
            'stop_reason': stop_reason,
            'boat_x_m': pose.get('x_m'),
            'boat_y_m': pose.get('y_m'),
            'boat_yaw_deg': pose.get('yaw_deg'),
            'speed_mps': pose.get('speed_mps'),
            'yaw_rate_dps': pose.get('yaw_rate_dps'),
            'target_x_m': target.get('x_m'),
            'target_y_m': target.get('y_m'),
            'pose_source': snap.get('source'),
            'vision_age_ms': snap.get('vision_age_ms'),
            **imu_fields,
        }
        self.dataset.record(row)

    def boat_request(self, method, endpoint, payload):
        # Keep upstream replies and their recorded command order identical.
        with self.boat_lock:
            sent_ms = monotonic_ms()
            is_control = (method, endpoint) == ('POST', 'control')
            if is_control:
                validate_command(payload)
            before = self.telemetry.command_started(payload, sent_ms) if is_control else None
            try:
                status, body = self.boat.request(method, '/v1/' + endpoint, payload)
            except ApiError as error:
                if error.status >= 500 or error.code == 'invalid_session':
                    self.telemetry.on_link_loss()
                raise
            received_ms = monotonic_ms()
            if (method, endpoint) == ('GET', 'status'):
                self.telemetry.on_status(body, sent_ms, received_ms)
            elif (method, endpoint) == ('POST', 'arm'):
                self.telemetry.on_arm(body['session_id'], received_ms)
                self._record_current_state(
                    'arm',
                    t_ms=received_ms,
                    boat_state='armed',
                    ack_output={'steering': 0.0, 'throttle_pct': 0},
                )
            elif is_control:
                self.telemetry.on_control(payload, body, received_ms, before)
                self._record_current_state(
                    'control',
                    t_ms=received_ms,
                    seq=body['seq'],
                    cmd=payload,
                    ack_output=body['output'],
                    boat_state='armed',
                )
            elif (method, endpoint) == ('POST', 'stop'):
                self.autopilot.on_external_stop()
                self.telemetry.on_stop(received_ms)
                self._record_current_state(
                    'stop',
                    t_ms=received_ms,
                    boat_state='stopped',
                    stop_reason='requested',
                    ack_output={'steering': 0.0, 'throttle_pct': 0},
                )
            return status, body

    def close(self):
        if hasattr(self, 'autopilot') and self.autopilot:
            self.autopilot.stop()
        if self.boat:
            self.boat.close()
        self.pan.close()
        self.telemetry.close()
        self.dataset.close()


def _object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('duplicate field')
        result[key] = value
    return result


class _NoDelayThreadingHTTPServer(ThreadingHTTPServer):
    daemon_threads = True


def make_server(app, port=8780):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def setup(self):
            super().setup()
            try:
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.connection.settimeout(15.0)
            except OSError:
                pass

        def log_message(self, *args):
            pass

        def send_json(self, status, data):
            raw = b'' if status == 204 else json.dumps(data, allow_nan=False, ensure_ascii=False).encode()
            self.send_response(status)
            if status != 204:
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(raw)))
            if status >= 400:
                self.close_connection = True
                self.send_header('Connection', 'close')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            if raw:
                try:
                    self.wfile.write(raw)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        def send_csv(self, status, attachment):
            self.send_response(status)
            self.send_header('Content-Type', 'text/csv; charset=utf-8')
            self.send_header('Content-Disposition', f'attachment; filename="{attachment.filename}"')
            self.send_header('Content-Length', str(len(attachment.data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            try:
                self.wfile.write(attachment.data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def guard(self):
            own_port = self.server.server_address[1]
            hosts = {f'127.0.0.1:{own_port}', f'localhost:{own_port}'}
            origins = app.origins | {f'http://{host}' for host in hosts}
            if self.headers.get('Host') not in hosts or self.headers.get('Origin') not in (None, *origins) or self.headers.get('Sec-Fetch-Site') == 'cross-site':
                raise ApiError(403, 'forbidden')

        def dispatch(self, method):
            try:
                self.guard()
                payload = None
                if method == 'POST':
                    if self.headers.get_content_type() != 'application/json' or self.headers.get('Transfer-Encoding'):
                        raise ApiError(400, 'invalid_command')
                    try:
                        length = int(self.headers.get('Content-Length', '0'))
                        if not 0 < length <= MAX_BODY:
                            raise ValueError()
                        payload = json.loads(self.rfile.read(length), object_pairs_hook=_object, parse_constant=lambda _: (_ for _ in ()).throw(ValueError()))
                    except (ValueError, UnicodeError, OSError):
                        raise ApiError(400, 'invalid_command') from None
                    if not isinstance(payload, dict):
                        raise ApiError(400, 'invalid_command')
                status, body = app.handle(method, urlsplit(self.path).path, payload)
                if isinstance(body, CsvAttachment):
                    self.send_csv(status, body)
                else:
                    self.send_json(status, body)
            except ApiError as exc:
                self.send_json(exc.status, {'code': exc.code, 'message': ERROR_MESSAGES.get(exc.code, ERROR_MESSAGES['unavailable'])})
            except Exception:
                self.send_json(500, {'code': 'unavailable', 'message': ERROR_MESSAGES['unavailable']})

        def do_GET(self):
            self.dispatch('GET')

        def do_POST(self):
            self.dispatch('POST')

    return _NoDelayThreadingHTTPServer(('127.0.0.1', port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8780)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('port must be 1-65535')
    try:
        app = Application()
    except (ValueError, OSError):
        parser.error('invalid API backend configuration; check modes and server environment settings')
    server = make_server(app, args.port)
    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    print(f'API bridge http://127.0.0.1:{args.port} | boat={app.mode} pantilt={app.pantilt_mode}', flush=True)
    try:
        server.serve_forever(poll_interval=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        app.close()


if __name__ == '__main__':
    main()
