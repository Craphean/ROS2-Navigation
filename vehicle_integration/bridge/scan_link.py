"""One datagram per projected scan, including its original acquisition time."""
import math
from pathlib import Path
import struct
import sys

from cloud_scan import BINS
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from link import Link, fresh, host_monotonic

PACKET = struct.Struct('!dII' + str(BINS) + 'f')


class ScanLink(Link):
    def send_scan(self, sec, nsec, ranges):
        self.send_packet(PACKET.pack(host_monotonic(), sec, nsec, *ranges))

    def latest_scan(self):
        latest = None
        while True:
            try:
                packet = self.sock.recv(PACKET.size + 1)
            except BlockingIOError:
                return latest
            if len(packet) != PACKET.size:
                continue
            sent, sec, nsec, *ranges = PACKET.unpack(packet)
            if (fresh(sent, host_monotonic()) and nsec < 10**9
                    and all(math.isfinite(v) and v >= 0 for v in ranges)):
                latest = (sec, nsec, ranges)
