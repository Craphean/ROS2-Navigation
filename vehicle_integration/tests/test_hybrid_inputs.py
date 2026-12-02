import math
import os
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np

KIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KIT / 'bridge'))
sys.path.insert(0, str(KIT / 'hybrid'))
sys.path.insert(0, str(KIT / 'ros1_ws/src/cav_control/scripts'))
from cloud_scan import Projection, xyz_fields
from scan_link import ScanLink


class CloudProjectionTest(unittest.TestCase):
    def test_organized_padding_and_endianness(self):
        for prefix in ('<', '>'):
            data = b''.join(struct.pack(prefix+'fffd', n, n+1, n+2, 99) + bytes(6) for n in (1, 3))
            fields = [NS(name=k, datatype=7, offset=i*4, count=1) for i,k in enumerate('xyz')]
            msg = NS(data=data, is_bigendian=prefix=='>', fields=fields, height=2, width=1,
                     point_step=20, row_step=26)
            np.testing.assert_equal(xyz_fields(msg), [[1,3],[2,4],[3,5]])
            msg.point_step = 9
            with self.assertRaises(ValueError):
                xyz_fields(msg)

    def test_mount_body_height_unknown_and_nearest(self):
        p = Projection((.5,0.,1.,0.,0.,math.pi/2), (1.,.4,.4), (.15,1.5), 12.)
        points = np.array([[3,0,0],[2,0,0],[.2,0,0],[0,3,-1],[0,1,2],
                           [0,0,0],[13,0,0],[math.nan,1,0]], dtype=float)
        expected = np.zeros(360)
        expected[270] = 2
        np.testing.assert_allclose(p.ranges(*points.T), expected)
        p = Projection((0.,0.,1.,0.,math.pi/2,0.), (1.,.4,.4), (.15,1.5), 12.)
        expected[:] = 0
        expected[180] = 2
        np.testing.assert_allclose(p.ranges(*np.array([[0.,0.,2.]]).T), expected)
        with self.assertRaises(ValueError):
            p.ranges(*np.zeros((3,2)))

    def test_full_scan_link_does_not_truncate(self):
        with tempfile.TemporaryDirectory(dir='/tmp') as tmp:
            sender, receiver = ScanLink('ros1', tmp), ScanLink('ros2', tmp)
            try:
                fields = [1750000000, 123456789] + [i/37. for i in range(360)]
                sender.send_scan(*fields[:2], fields[2:])
                sec, ns, ranges = receiver.latest_scan()
                self.assertEqual((sec, ns), tuple(fields[:2]))
                np.testing.assert_allclose(ranges, fields[2:])
            finally:
                sender.close()
                receiver.close()

    def test_supervisor_stops_peer_on_exit(self):
        with tempfile.TemporaryDirectory() as tmp:
            pid = Path(tmp) / 'peer.pid'
            edge = [sys.executable, '-c',
                    'import os, pathlib, sys, time; pathlib.Path(sys.argv[1]).write_text(str(os.getpid())); time.sleep(30)', str(pid)]
            team = [sys.executable, '-c',
                    'import pathlib, sys, time\nfor _ in range(100):\n if pathlib.Path(sys.argv[1]).exists(): break\n time.sleep(.01)', str(pid)]
            from start_team import supervise
            with self.assertRaises(RuntimeError):
                supervise((edge, None), (team, None))
            with self.assertRaises(ProcessLookupError):
                os.kill(int(pid.read_text()), 0)


if __name__ == '__main__':
    unittest.main()
