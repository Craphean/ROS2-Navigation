import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'hybrid'))
from finalize_site import classify, finalize
from score_coverage import Reference


def zone(role, x0, y0, x1, y1):
    ring = [[x0,y0],[x1,y0],[x1,y1],[x0,y1],[x0,y0]]
    return {'type':'Feature','properties':{'role':role},
            'geometry':{'type':'Polygon','coordinates':[ring]}}


class ReviewedSite(unittest.TestCase):
    def setUp(self):
        floor = np.ones((15,20),bool)
        obstacle = np.zeros_like(floor)
        obstacle[6,7] = True
        floor[6,6] = False
        ambig = np.zeros_like(floor)
        ambig[7,7] = True
        self.evidence = dict(floor_candidate=floor, obstacle_candidate=obstacle, ambiguous=ambig)
        self.meta = dict(origin=[0,0], frame_id='world', resolution=1, pcd_sha256='a'*64)
        self.zones = {'type':'FeatureCollection','features':[zone('include',0,0,20,15)]}
        self.starts = {'robot1':[3.5,4.5],'robot2':[3.5,5.5]}

    def result(self, clearance=0.):
        return classify(self.evidence,self.meta,self.zones,self.starts,clearance)

    def test_precedence_and_thin_exclusions(self):
        self.zones['features'] += [zone('no_go',10.02,0,10.15,15),
                                    zone('unknown',7,7,8,8)]
        m, info = self.result()
        self.assertTrue(m['no_go'][4,10])
        self.assertFalse(m['eligible'][:,12:].any())  # disconnected
        self.assertTrue(m['occupied'][6,7] or m['unknown'][6,7])
        self.assertTrue(m['unknown'][7,7] and m['unknown'][6,6])
        self.assertFalse(m['eligible'][7,7] or m['eligible'][6,6])
        self.assertTrue(m['eligible'][4,3])
        self.assertTrue((sum(m[k].astype(int) for k in ('known_free','unknown','occupied','no_go'))==1).all())
        self.assertEqual(info['eligible_count'],int(m['eligible'].sum()))

    def test_vehicle_margin(self):
        m0,_ = self.result()
        m1,_ = self.result(.25)
        self.assertTrue(m0['eligible'][5,7] and not m1['eligible'][5,7])
        self.assertTrue(m0['occupied'][6,7])
        self.assertLess(m1['eligible'].sum(),m0['eligible'].sum())

    def test_require_review_and_valid_start(self):
        self.zones['features'] = []
        with self.assertRaisesRegex(ValueError,'include'): self.result()
        self.zones['features'] = [zone('include',0,0,20,15),zone('no_go',1,1,5,6)]
        with self.assertRaisesRegex(ValueError,'robot1'): self.result()
        bad = zone('include',0,0,20,15)
        bad['geometry']['coordinates'][0] = [[0,0],[12,15],[0,10],[8,0],[0,0]]
        self.zones['features'] = [bad]
        with self.assertRaisesRegex(ValueError,'Self-intersecting|zero area'): self.result()

    def test_compatible_with_frozen_scorer(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)
            np.savez_compressed(p/'evidence.npz',**self.evidence)
            (p/'evidence.json').write_text(json.dumps(self.meta))
            zones = p/'survey.geojson'
            zones.write_text(json.dumps(self.zones))
            out = p/'result'
            info = finalize(p,zones,out,self.starts,0.)
            self.assertEqual(Reference.load(out).metadata['eligible_count'],info['eligible_count'])
            self.assertEqual(info['zones_sha256'],hashlib.sha256(zones.read_bytes()).hexdigest())
            with self.assertRaises(FileExistsError): finalize(p,zones,out,self.starts,0.)
