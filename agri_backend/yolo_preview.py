"""Run one background YOLO process while a browser is requesting detection frames."""

import logging
import os
from pathlib import Path
from secrets import token_urlsafe
import signal
import subprocess
from threading import Lock
from time import monotonic


ROOT = Path(__file__).resolve().parents[1]
LEASE_SECONDS = 5.0
STOP_SECONDS = 2.0
RETRY_SECONDS = 8.0
LOGGER = logging.getLogger(__name__)


class YoloPreview:
    def __init__(self):
        self.lock = Lock()
        self.leases = {}
        self.process = None
        self.stop_deadline = None
        self.retry_at = 0.0
        self.closed = False

    def acquire(self):
        with self.lock:
            lease = token_urlsafe(24)
            self.leases[lease] = monotonic() + LEASE_SECONDS
            return lease

    def renew(self, lease):
        with self.lock:
            now = monotonic()
            if self.leases.get(lease, 0.0) <= now:
                return False
            self.leases[lease] = now + LEASE_SECONDS
            return True

    def release(self, lease):
        with self.lock:
            self.leases.pop(lease, None)

    def status(self):
        with self.lock:
            return 'error' if monotonic() < self.retry_at else 'starting'

    def update(self, annotated_publisher):
        with self.lock:
            if self.closed:
                return
            now = monotonic()
            self.leases = {lease: deadline for lease, deadline in self.leases.items() if deadline > now}
            if self.process is not None and self.process.poll() is not None:
                if self.stop_deadline is None:
                    LOGGER.warning('YOLO preview exited with code %s', self.process.returncode)
                    self.retry_at = now + RETRY_SECONDS
                self.process = None
                self.stop_deadline = None

            if not self.leases:
                self.retry_at = 0.0
            if self.process is not None:
                if not self.leases and self.stop_deadline is None:
                    self.send_signal(signal.SIGINT)
                    self.stop_deadline = now + STOP_SECONDS
                elif self.stop_deadline is not None and now >= self.stop_deadline:
                    self.send_signal(signal.SIGKILL)
            elif self.leases and now >= self.retry_at and not annotated_publisher():
                try:
                    self.process = self.start_process()
                except OSError:
                    LOGGER.exception('Cannot start YOLO preview')
                    self.retry_at = now + RETRY_SECONDS

    def start_process(self):
        log_directory = ROOT / '.runtime/yolo_web'
        log_directory.mkdir(parents=True, exist_ok=True)
        command = ['bash', str(ROOT / 'agri_vision/yolo/run_yolo26.sh'), 'rgbd', '--max-fps', '3', '--quiet']
        env = dict(os.environ, AGRI_YOLO_WEB_PARENT=str(os.getpid()))
        with (log_directory / 'inference.log').open('wb') as log:
            return subprocess.Popen(command, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def send_signal(self, sig):
        try:
            os.killpg(self.process.pid, sig)
        except ProcessLookupError:
            pass

    def close(self):
        with self.lock:
            self.closed = True
            self.leases.clear()
            if self.process is None:
                return
            if self.process.poll() is None:
                self.send_signal(signal.SIGINT)
                try:
                    self.process.wait(timeout=STOP_SECONDS)
                except subprocess.TimeoutExpired:
                    self.send_signal(signal.SIGKILL)
                    self.process.wait(timeout=STOP_SECONDS)
            self.process = None
