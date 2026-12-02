import csv
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'hybrid'))
from register_site import FIELDS, read_landmarks, register


class Registration(unittest.TestCase):
    def test_direction_origin_and_held_out_residual(self):
        # Synthetic +90 degree transform and an intentionally offset check label.
        rows = [('a','fit',(0,0),(10,-4)),('b','fit',(3,0),(10,-1)),
                ('c','fit',(0,2),(8,-4)),('d','check',(1,2),(8.3,-3))]
        result = register(rows, map_origin=(1.,2.,0.), local_pose=(0.,0.,math.pi))
        np.testing.assert_allclose(result['scene_robot_start'], [8,-3,math.pi/2], atol=1e-12)
        np.testing.assert_allclose(result['pose_in_pcd_world'], [10,-4,-math.pi/2], atol=1e-12)
        self.assertAlmostEqual(result['fit']['rmse_m'], 0.)
        self.assertAlmostEqual(result['check']['max_m'], .3)
        self.assertAlmostEqual(result['residuals'][-1]['dx_m'], -.3)

    def test_scale_not_fitted_and_collinear_valid(self):
        rows = [(str(i),'fit',(float(i),0.),(float(2*i),0.)) for i in range(3)]
        r = register(rows)
        self.assertEqual(r['scale'], 1.)
        self.assertAlmostEqual(r['diagnostic_best_similarity_scale'], 2.)
        self.assertGreater(r['fit']['rmse_m'], 0.)
        self.assertIsNone(r['check']['rmse_m'])
        self.assertTrue(any('collinear' in d for d in r['diagnostics']))

    def test_coincident_or_reflected_geometry(self):
        with self.assertRaisesRegex(ValueError, 'rotation'):
            register([('a','fit',(0,0),(1,2)),('b','fit',(0,0),(2,3))])
        r = register([('a','fit',(0,0),(0,0)),('b','fit',(3,0),(-3,0)),
                      ('c','fit',(0,1),(0,1))])
        self.assertTrue(any('Reflected' in d for d in r['diagnostics']))
        self.assertGreater(r['fit']['rmse_m'], .1)

    def test_csv_schema_duplicate_check_and_bad_input(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'points.csv'
            with path.open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(FIELDS)
                writer.writerows([('A',2,1,0,0,'fit'),('B',3,1,1,0,'fit'),('C',3,4,1,3,'check')])
            r = register(read_landmarks(path))
            self.assertEqual(r['scene_robot_start'], [2.,1.,0.])
            with path.open('a') as f:
                f.write('D,3,1,1,0,check\n')
            with self.assertRaisesRegex(ValueError, 'Repeated'):
                read_landmarks(path)
            path.write_text(','.join(FIELDS)+'\nP,inf,0,0,0,fit\n')
            with self.assertRaisesRegex(ValueError, 'line 2'):
                read_landmarks(path)


if __name__ == '__main__':
    unittest.main()
