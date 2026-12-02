"""Portable tests for known-pose map fusion and the shared ROS message edges."""
from array import array
from concurrent.futures import ThreadPoolExecutor
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'hybrid'))
from world_core import compose, fuse, observation, qualified_frame


def grid(data, origin=(0., 0., 0.), res=1.):
    values = np.array(data, dtype=int)
    h, w = values.shape
    return observation(w, h, res, origin, values.flatten(), 10000)


class GridFusion(unittest.TestCase):
    def test_sources_contribute_and_occupancy_wins(self):
        a = grid([[0, 100, -1], [0, -1, -1]])
        b = grid([[0, 50], [100, 0]], (1., 0., 0.))
        result = fuse([a, b])
        self.assertEqual(result.origin, (0., 0., 0.))
        self.assertEqual(result.data.tolist(), [[0, 100, 50], [0, 100, 0]])

    def test_rotation_and_negative_coordinates(self):
        a = grid([[0, -1], [-1, -1]])
        b = grid([[0, 100]], (0., -1., math.pi/2))
        result = fuse([a, b])
        self.assertEqual(result.origin, (-1., -1., 0.))
        self.assertEqual(result.data.tolist(), [[0, -1, -1], [100, 0, -1], [-1, -1, -1]])

    def test_arbitrary_rotation_conserves_intersected_obstacle(self):
        a = grid([[100]], (1., 1., math.pi/4))
        result = fuse([a])
        self.assertEqual(result.data.tolist(), [[100, 100], [100, 100]])
        # The right-angled case merely touches adjacent cells; no obstacle spill.
        perpendicular = fuse([grid([[100]], (1., 0., math.pi/2)), grid([[-1, -1]])])
        self.assertEqual(perpendicular.data.tolist(), [[100, -1]])

    def test_obstacle_at_subcell_boundary(self):
        # Rotated cell corners have no occupied centre in the second row.
        a = grid([[-1,-1], [-1,-1]])
        b = grid([[80]], (0.25, 0.25, 0.))
        self.assertEqual(fuse([a,b]).data.tolist(), [[80,80],[80,80]])

    def test_different_resolution_resample(self):
        a = grid([[-1, 0], [-1, 0]], res=.5)
        b = grid([[60]])
        self.assertEqual(fuse([a,b]).data.tolist(), [[60,60],[60,60]])

    def test_validation_and_origins(self):
        self.assertEqual(compose((2.,3.,math.pi/2), (1.,0.,0.)), (2.,4.,math.pi/2))
        for values in ([200], [-3], [1,2], [0.25]):
            with self.assertRaises(ValueError):
                observation(1, 1, 1., (0.,0.,0.), values, 100)
        with self.assertRaises(ValueError):
            fuse([grid([[0]]), grid([[1]], (1e5,0.,0.))], max_cells=1000)
        self.assertEqual(qualified_frame('robot1', '/robot1/laser'), 'robot1/laser')
        for name in ('/robot2/laser', 'world', '', '..', 'sensor//x'):
            with self.assertRaises(ValueError):
                qualified_frame('robot1', name)


class TeamEdges(unittest.TestCase):
    def setUp(self):
        modules = {name: MagicMock() for name in ('rclpy','rclpy.node','rclpy.qos',
                   'geometry_msgs.msg','nav_msgs.msg','sensor_msgs.msg','tf2_msgs.msg')}
        modules['rclpy.node'].Node = object
        modules['tf2_msgs.msg'].TFMessage = SimpleNamespace
        spec = importlib.util.spec_from_file_location('team_edges', ROOT/'hybrid/team_world.py')
        team = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(team)
        self.node = team.TeamWorld.__new__(team.TeamWorld)
        self.node.warn = Mock()
        self.clock = SimpleNamespace(nanoseconds=2*10**9)
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: self.clock)
        self.node.max_cloud_age = 0.4
        self.node.max_cells = 10000
        self.node.last_cloud = {}
        self.node.cloud_pub, self.node.map_pub = Mock(), Mock()
        self.node.static, self.node.dynamic = Mock(), Mock()
        self.node.static_by_child = {}
        self.node.published = None
        self.node.maps = {}
        self.node.worker = ThreadPoolExecutor(max_workers=1)
        self.addCleanup(self.node.worker.shutdown)
        self.node.cached_msg = self.node.pending = None
        self.node.last_publish = -math.inf

    def test_late_sensor_streams_and_octomap_ray_origin(self):
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=2,nanosec=0),
                              frame_id='lidar'), data=b'xyz')
        self.node.on_cloud('robot1', msg)
        self.assertEqual(msg.header.frame_id, 'robot1/lidar')
        self.assertEqual(msg.data, b'xyz')
        self.assertEqual(msg.header.stamp.sec, 2)
        self.node.on_cloud('robot1', msg)
        msg.header.frame_id, msg.header.stamp.sec = 'lidar', 0
        self.node.on_cloud('robot2', msg)
        self.node.cloud_pub.publish.assert_called_once()

    def test_global_tf_keeps_both_trees_separate(self):
        def transform():
            value = SimpleNamespace(translation=SimpleNamespace(x=1.,y=0.,z=.4),
                                    rotation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))
            return SimpleNamespace(header=SimpleNamespace(frame_id='base_link'),child_frame_id='sensor',
                                   transform=value)
        for ns in ('robot1','robot2'):
            self.node.relay_tf(ns, SimpleNamespace(transforms=[transform()]), True)
        tfs = self.node.static.publish.call_args.args[0].transforms
        self.assertEqual({(q.header.frame_id,q.child_frame_id) for q in tfs},
                         {('robot1/base_link','robot1/sensor'),('robot2/base_link','robot2/sensor')})

    def test_stationary_maps_keep_their_stamp_and_accept_new_peer_data(self):
        self.node.maps['robot1'] = (2*10**9, grid([[0]]))
        self.node.merge()
        self.node.map_pub.publish.assert_not_called()
        self.node.maps['robot2'] = (2*10**9, grid([[100]]))
        self.node.merge()
        self.node.pending[1].result(timeout=1)
        self.node.merge()
        result = self.node.map_pub.publish.call_args.args[0]
        self.assertEqual(result.header.frame_id, 'world')
        self.assertEqual(result.data, array('b',[100]))
        # A parked robot repeats the same SLAM header for 30 seconds; a late
        # coordinator subscriber must still receive its part of the shared map.
        self.clock.nanoseconds += 30*10**9
        self.node.last_publish -= 2.
        self.node.merge()
        self.assertEqual(self.node.map_pub.publish.call_count, 2)
        self.assertEqual(result.header.stamp.sec, 2)
        self.node.maps['robot2'] = (32*10**9, grid([[0]]))
        self.node.merge()
        self.node.pending[1].result(timeout=1)
        self.node.merge()
        updated = self.node.map_pub.publish.call_args.args[0]
        self.assertEqual(updated.header.stamp.sec, 32)
        self.assertEqual(updated.data, array('b',[0]))


if __name__ == '__main__':
    unittest.main()
