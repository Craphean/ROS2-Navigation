import csv
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'hybrid'))
from prepare_site_cloud import prepare
from register_site_3d import fit_3d


class SurveyTests(unittest.TestCase):
    def test_sparse_and_overhead_do_not_become_floor(self):
        x, y = np.meshgrid(np.arange(0., 12., .06), np.arange(0., 4., .06))
        floor = np.c_[x.ravel(), y.ravel(), np.zeros(x.size), np.ones(x.size)]
        upper = np.array([[20., 2., 4., 1.], [20.02, 2.04, 4.05, 1.]])
        # A small, realistic vertical spread avoids a degenerate quantile sample.
        floor[:, 2] = np.random.default_rng(3).normal(0, .008, len(floor))
        data = np.vstack((floor, upper)).astype('<f4')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pcd, evidence = root/'survey.pcd', root/'evidence'
            header = ('FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                      f'POINTS {len(data)}\nDATA binary\n')
            pcd.write_bytes(header.encode('ascii') + data.tobytes())
            info = prepare(pcd, evidence, .2, 1.5)
            with np.load(evidence/'evidence.npz') as cells:
                self.assertTrue(cells['floor_candidate'][8, 8])
                self.assertTrue(cells['ambiguous'][10, 100])
                self.assertEqual(cells['return_count'][10, 82], 0)
                self.assertFalse(cells['floor_candidate'][10, 82])
            self.assertEqual(info['points'], len(data))

    def test_3d_registration_and_independent_check(self):
        x = np.array([[0, 0, 0], [2, 0, 0], [0, 3, 0], [1, 1, 3], [4, 1, 2]])
        rotation = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        y = x @ rotation.T + [7, -2, 1]
        y[-1, 2] += .6
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'observations.csv'
            with path.open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow('id,role,local_x,local_y,local_z,pcd_x,pcd_y,pcd_z'.split(','))
                for i, (local, ref) in enumerate(zip(x, y)):
                    writer.writerow([i, 'check' if i==4 else 'fit', *local, *ref])
            report = fit_3d(path)
            np.testing.assert_allclose(np.asarray(report['transform_4x4_row_major'])[:3,:3], rotation, atol=1e-9)
            self.assertAlmostEqual(report['fit']['max_m'], 0.)
            self.assertAlmostEqual(report['check']['max_m'], .6)
