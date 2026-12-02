"""Small latest-sample link between two Python processes on one Linux kernel."""
import errno
import fcntl
import json
import math
import os
import socket
import stat
import time
from pathlib import Path

MAX_AGE = 0.25


def host_monotonic():
    # A shared kernel epoch is required when ROS 1 and ROS 2 run in separate
    # interpreters. Some Python versions use a per-process monotonic origin.
    return time.clock_gettime(time.CLOCK_MONOTONIC)


def fresh(stamp, now):
    return math.isfinite(stamp) and 0 <= now - stamp <= MAX_AGE


class Link:
    def __init__(self, side, directory=None):
        directory = Path(directory or os.environ.get(
            'CAV_LINK_DIR', '/tmp/cav-nav-' + str(os.getuid())))
        directory.mkdir(mode=0o700, exist_ok=True)
        info = directory.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise RuntimeError('Link directory must be private (0700) and owned by the current UID')
        self.lock = (directory / (side + '.lock')).open('a')
        self.path = directory / side
        self.peer = str(directory / ('ros1' if side == 'ros2' else 'ros2'))
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.sock.setblocking(False)
            if self.path.exists():
                self.path.unlink()
            self.sock.bind(str(self.path))
        except OSError:
            self.sock.close()
            self.lock.close()
            raise

    def send(self, fields):
        data = json.dumps([host_monotonic(), *fields], allow_nan=False).encode()
        self.send_packet(data)

    def send_packet(self, data):
        try:
            self.sock.sendto(data, self.peer)
        except OSError as exc:
            if exc.errno not in (errno.ENOENT, errno.ECONNREFUSED, errno.EAGAIN, errno.ENOBUFS):
                raise

    def latest(self, count):
        latest = None
        while True:
            try:
                data = self.sock.recv(2048)
            except BlockingIOError:
                break
            try:
                fields = json.loads(data)
                if (len(fields) != count + 1 or not all(type(v) in (float, int)
                        and math.isfinite(v) for v in fields)):
                    continue
                if fresh(fields[0], host_monotonic()):
                    latest = fields
            except (ValueError, TypeError, OverflowError):
                continue
        return latest

    def close(self):
        if self.sock.fileno() == -1:
            return
        self.sock.close()
        self.path.unlink(missing_ok=True)
        self.lock.close()
