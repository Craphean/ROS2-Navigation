import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

HYBRID = Path(__file__).resolve().parents[1]/'hybrid'
sys.path.insert(0, str(HYBRID))
from reference_map import build_reference, write_reference


def three_rooms():
    return dict(bounds=[-4., -3., 8., 3.], wall_height=2.6,
                boxes=[[.05,-3.,.1,3.,2.], [4.,-3.,5.,3.,.2]],
                robot1=[-2.4, .5, 0.], robot2=[2.4, .5, 0.])


class ReferenceMap(unittest.TestCase):
    def test_thin_wall_multistart_disconnected_room(self):
        data = three_rooms()
        blocked, eligible, meta = build_reference(data, 1.)
        self.assertTrue(blocked[:, 4].all())  # thin wall crossing one column
        self.assertFalse(eligible[:, 9:].any())  # third room, no start
        self.assertTrue(eligible[2, 6] and eligible[2, 2])
        self.assertTrue(blocked[0].all() and blocked[-1].all())
        self.assertEqual(meta['eligible_count'], 24)
        self.assertEqual(meta['eligible_area_m2'], 24.)
        self.assertFalse((blocked & eligible).any())

    def test_clearance_and_partial_boundary(self):
        data = three_rooms()
        data['bounds'][2] = 8.4
        blocked, eligible, _ = build_reference(data, .2)
        data['bounds'][2] = 8.41
        padded, _, _ = build_reference(data, .2)
        self.assertEqual(padded.shape[1], blocked.shape[1]+1)
        self.assertTrue(padded[:, -1].all())
        data['bounds'][2] = 8.4
        _, inset, _ = build_reference(data, .2, .6)
        self.assertLess(inset.sum(), eligible.sum())
        self.assertFalse((inset & ~eligible).any())

    def test_invalid_inputs(self):
        for x in (-4., -.01, 8.):
            data = three_rooms()
            data['robot1'][0] = x if x != -.01 else .06
            with self.assertRaisesRegex(ValueError, 'robot1'):
                build_reference(data, .1)
        for res, clearance in [(0,0), (1e-20,0), (.1,float('nan')), (1,5)]:
            with self.assertRaises(ValueError):
                build_reference(three_rooms(), res, clearance)

    def test_outputs_and_no_overwrite(self):
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            scene = base/'scene.json'
            scene.write_text(json.dumps(three_rooms()))
            out = base/'v1'
            meta = write_reference(scene, out, 1.)
            self.assertEqual(meta['scene_sha256'], hashlib.sha256(scene.read_bytes()).hexdigest())
            with np.load(out/'reference.npz') as z:
                self.assertEqual(z['eligible'].dtype, np.bool_)
                image = (out/'eligible.pgm').read_bytes().split(b'\n',3)[3]
                self.assertTrue(np.array_equal(np.flipud(z['eligible']).flatten(), np.frombuffer(image,dtype='u1')>0))
            with self.assertRaises(FileExistsError):
                write_reference(scene, out, 1.)
            self.assertEqual(json.loads((out/'reference.json').read_text()), meta)


if __name__ == '__main__':
    unittest.main()
