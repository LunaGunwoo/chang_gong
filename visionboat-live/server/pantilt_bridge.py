"""On-demand local or SSH adapter for the existing Pi JSON-line driver.

Importing or constructing this adapter does not start SSH or servo output.
Responses describe commanded angles, never measured mechanical feedback.
"""
import json
import os
from pathlib import Path
import re
import secrets
import select
import shlex
import subprocess
import sys
import threading
import time

if __package__:
    from .pantilt_driver import Limits
else:
    from pantilt_driver import Limits


def _remote_path(value):
    if not isinstance(value, str) or not value or value.startswith('-') or '\n' in value:
        raise ValueError('invalid remote driver path')
    return '$HOME/' + shlex.quote(value[2:]) if value.startswith('~/') else shlex.quote(value)


class PiBridge:
    def __init__(self, environ=None, *, local=False):
        env = os.environ if environ is None else environ
        if local:
            if not env.get('PANTILT_LIMITS'):
                raise ValueError('local PanTilt requires a measured PANTILT_LIMITS file')
            limits_path = Path(env['PANTILT_LIMITS']).expanduser().resolve()
            driver_path = Path(env.get('PANTILT_DRIVER', Path(__file__).with_name('pantilt_driver.py'))).expanduser().resolve()
            self.limits = Limits.from_file(limits_path, require_all=True)
            self.command = [sys.executable, '-u', str(driver_path), '--hardware',
                            '--limits', str(limits_path), '--idle-ms', '1200']
        else:
            host = env.get('PANTILT_HOST', 'robot_project@raspberrypi.local')
            if not re.fullmatch(r'(?:[A-Za-z_][A-Za-z0-9_.-]*@)?[A-Za-z0-9][A-Za-z0-9_.-]*', host):
                raise ValueError('invalid PANTILT_HOST')
            remote_driver = _remote_path(env.get('PANTILT_DRIVER', '~/boat_pantilt_pi.py'))
            remote_limits = _remote_path(env.get('PANTILT_LIMITS', '~/boat-pantilt-live.json'))
            self.limits = Limits.from_file(Path(__file__).with_name('pantilt-limits.json'), require_all=True)
            self.command = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4',
                            '-o', 'StrictHostKeyChecking=yes', '--', host,
                            f'python3 -u {remote_driver} --hardware --limits {remote_limits} --idle-ms 1200']
        self.position = {'pan_deg': 90.0, 'tilt_deg': 90.0}
        self.driver = None
        self.session = None
        self.lock = threading.RLock()

    def status(self):
        with self.lock:
            connected = bool(self.session and self.driver and self.driver.poll() is None)
            return {'connected': connected, **self.position}

    def connect(self):
        with self.lock:
            self.close()
            self.driver = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                           stderr=subprocess.DEVNULL, bufsize=0)
            self._request({'op': 'release'}, timeout=6)
            self.session = secrets.token_urlsafe(24)
            return self.session

    def _request(self, command, timeout=2):
        if self.driver is None or self.driver.poll() is not None:
            raise ConnectionError('Pi driver is disconnected')
        try:
            self.driver.stdin.write((json.dumps(command) + '\n').encode())
            self.driver.stdin.flush()
            deadline = time.monotonic() + timeout
            data = bytearray()
            while not data.endswith(b'\n'):
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not select.select([self.driver.stdout], [], [], remaining)[0]:
                    raise TimeoutError('Pi driver timed out')
                chunk = os.read(self.driver.stdout.fileno(), 4096)
                if not chunk or len(data) + len(chunk) > 4096:
                    raise ConnectionError('invalid Pi driver response')
                data.extend(chunk)
            reply = json.loads(data)
            if reply.get('ok') is not True:
                raise ValueError('Pi driver rejected command')
            expected = command.get('pan_deg'), command.get('tilt_deg')
            if (reply.get('pan_deg'), reply.get('tilt_deg')) != expected:
                raise ValueError('Pi command acknowledgement mismatch')
        except (OSError, ValueError, KeyError, AttributeError, RuntimeError):
            self.close()
            raise

    def set_position(self, session, pan, tilt):
        position = {'pan_deg': pan, 'tilt_deg': tilt}
        self.limits.position(position)
        with self.lock:
            if not self.session or session != self.session:
                raise PermissionError('invalid pan/tilt session')
            self._request({**position, 'axis': 'both'})
            self.position = position

    def release(self, session=None):
        with self.lock:
            if session is not None and self.session is not None and session != self.session:
                raise PermissionError('invalid pan/tilt session')
            if self.session is not None:
                try:
                    self._request({'op': 'release'})
                finally:
                    self.close()

    def close(self):
        with self.lock:
            self.session = None
            driver, self.driver = self.driver, None
            if driver is None:
                return
            try:
                driver.stdin.close()
                driver.wait(timeout=1)
            except (OSError, subprocess.TimeoutExpired):
                driver.terminate()
                try:
                    driver.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    driver.kill()
                    driver.wait()
            finally:
                driver.stdout.close()
