import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'hybrid'))
from site_sim_scene import FREE, HIT, NO_GO, UNKNOWN, UNRESOLVED_OBSTACLE, make_scene
from sim_core import Lidar, Scene, Simulator, Vehicle, beam_directions


class ReviewedSceneTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.pcd = self.root / 'survey.pcd'
        # Two returns in each obstacle cell. Height follows the tilted survey floor.
        xyz = np.array([[8.2, 4.4, .35], [8.3, 4.5, .37],
                        [4.4, 8.2, 1.20], [4.4, 8.3, 1.21],
                        [1.4, 4.5, .36], [1.3, 4.4, .35]], dtype='<f4')
        xyz[:, 2] += .01 * xyz[:, 0] - .1
        points = np.zeros((len(xyz), 4), dtype='<f4')
        points[:, :3] = xyz
        header = ('FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                  f'POINTS {len(points)}\nDATA binary\n').encode()
        self.pcd.write_bytes(header + points.tobytes())
        self.evidence = self.root / 'evidence'
        self.reference = self.root / 'reference'
        self.evidence.mkdir()
        self.reference.mkdir()
        shape = (12, 12)
        digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
        e = dict(origin=[0, 0], shape=list(shape), resolution=1., frame_id='world',
                 pcd_sha256=digest(self.pcd), floor_plane_z_eq_ax_by_c=[.01, 0, -.1],
                 height_band_obstacle=[.12, 1.50], obstacle_min_returns=2)
        e_file = self.evidence / 'evidence.json'
        e_file.write_text(json.dumps(e))
        occupied = np.zeros(shape, dtype=bool)
        occupied[4, 8] = occupied[8, 4] = True
        no_go = np.zeros_like(occupied)
        no_go[4, [1, 6, 8]] = True
        raw_obstacle = occupied.copy()
        occupied &= ~no_go
        free = ~occupied & ~no_go
        free[1, 4] = False
        surveyed_floor = free.copy()
        surveyed_floor[4, 6] = True
        surveyed_unknown = np.zeros_like(free)
        surveyed_unknown[4, 1] = True
        raw_grid = self.evidence / 'evidence.npz'
        np.savez_compressed(raw_grid, floor_candidate=surveyed_floor, obstacle_candidate=raw_obstacle,
                            ambiguous=np.zeros_like(free))
        archive = self.reference / 'reference.npz'
        np.savez_compressed(archive, known_free=free, occupied=occupied, no_go=no_go,
                            roi=np.ones_like(free), reviewed_unknown=surveyed_unknown)
        data = {**e, 'reference_npz_sha256': digest(archive), 'evidence_json_sha256': digest(e_file),
                'evidence_npz_sha256': digest(raw_grid),
                'robot_starts': {'robot1': [5.5, 6.5], 'robot2': [4.5, 4.5]}}
        (self.reference / 'reference.json').write_text(json.dumps(data))
        self.out = self.root / 'scene'
        self.spec = make_scene(self.pcd, self.evidence, self.reference, self.out,
                               [.2, math.pi/2], .35, .04)
        self.world = Scene.read(self.out / 'scene.json')

    def test_only_measured_returns_at_scan_height_become_hits(self):
        self.assertEqual(self.world.cells[4, 8], HIT | NO_GO)
        self.assertEqual(self.world.cells[4, 6], FREE | NO_GO)
        self.assertEqual(self.world.cells[8, 4], UNRESOLVED_OBSTACLE)
        self.assertEqual(self.world.cells[4, 1], NO_GO)
        self.assertEqual(self.world.cells[1, 4], UNKNOWN)
        self.assertEqual(self.world.cells[0, 0], FREE)
        self.assertEqual(self.spec['slice_hit_cells'], 1)
        self.assertEqual(Scene.read(self.out / 'scene.json', 'robot1').start, (5.5, 6.5, .2))
        model = Simulator(self.world, Vehicle(), 0.)
        rays = beam_directions([0., -math.pi/2, math.pi/2, math.pi], [0.])
        readings = Lidar(self.world, .35, 12).ranges(model.world_pose(), rays)
        np.testing.assert_allclose(readings, [math.nan, 3.5, math.nan, math.nan], equal_nan=True)
        short = Lidar(self.world, .35, 2.).ranges(model.world_pose(), rays)
        self.assertTrue(np.isposinf(short).all())
        edge = Lidar(self.world, .35, 12.).ranges((5.5, 5.5, 0.), beam_directions([0.], [0.]))
        self.assertTrue(np.isnan(edge).all())

    def test_footprint_and_ray_stop_at_unreviewed_cell_before_wall(self):
        body = Vehicle()
        self.assertFalse(body.can_occupy((2.25, 4.5, 0.), self.world))
        self.assertTrue(body.can_occupy((2.5, 4.5, math.pi/2), self.world))
        self.assertFalse(body.can_occupy((4.5, 2.25, math.pi/2), self.world))
        self.assertFalse(body.can_occupy((4.5, 7.1, math.pi/2), self.world))
        self.assertFalse(body.can_occupy((7.1, 4.5, 0.), self.world))
        self.assertTrue(body.can_occupy((7.5, 4.5, math.pi/2), self.world))
        self.world.cells[4, 7] = UNKNOWN
        self.assertTrue(math.isnan(self.world.ray(4.5, 4.5, 1., 0., 12.)))

    def test_height_and_checksum_guards(self):
        with self.assertRaisesRegex(ValueError, 'height'):
            Lidar(self.world, .70, 12.)
        with self.assertRaisesRegex(ValueError, 'horizontal'):
            Lidar(self.world, .35, 12.).ranges(self.world.start, beam_directions([0.], [.1]))
        with self.assertRaisesRegex(ValueError, 'band'):
            make_scene(self.pcd, self.evidence, self.reference, self.root/'bad', [0, 0], .15, .1)
        with (self.out / 'cells.npy').open('ab') as f:
            f.write(b'tampered')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            Scene.read(self.out / 'scene.json')
        with self.pcd.open('ab') as f:
            f.write(b'different')
        with self.assertRaisesRegex(ValueError, 'survey'):
            make_scene(self.pcd, self.evidence, self.reference, self.root/'bad', [0, 0], .35, .04)


if __name__ == '__main__':
    unittest.main()
