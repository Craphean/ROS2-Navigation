import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

import numpy as np

HYBRID = Path(__file__).resolve().parents[1]/'hybrid'
sys.path.insert(0,str(HYBRID))
from score_coverage import Reference, score


def grid(values, origin=(0.,0.), yaw=0., resolution=1.):
    a = np.asarray(values)
    pose = NS(position=NS(x=origin[0], y=origin[1]), orientation=NS(
        x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))
    return NS(header=NS(frame_id='world'), info=NS(width=a.shape[1], height=a.shape[0],
              origin=pose, resolution=resolution), data=a.ravel())


def event(second, value):
    if isinstance(value,bool):
        return '/team/status', second*10**9, NS(data=json.dumps({'ready':value,'coordinator':value}))
    return '/map', second*10**9, value


class Coverage(unittest.TestCase):
    def setUp(self):
        self.ref = Reference(np.array([.5,1.5]),np.array([.5,.5]),{
            'frame_id':'world', 'eligible_count':2, 'scene_sha256':'scene', 'reference_npz_sha256':'mask'})

    def test_rotated_clipped_and_resampled(self):
        self.assertEqual(self.ref.count_free(grid([[0],[80]],(2.,0.),math.pi/2)),1)
        self.assertEqual(self.ref.count_free(grid([[15]],resolution=2.)),2)
        self.assertEqual(self.ref.count_free(grid([[-1,100]])),0)
        self.assertEqual(self.ref.count_free(grid([[0]],origin=(1.,0.))),1)

    def test_window_results(self):
        data = [event(8,False),event(9,grid([[-1,0]])),event(10,True),
                event(13,grid([[0,5]])),event(15,grid([[0,100]])),event(16,True)]
        result = score(self.ref, data, 5.)
        self.assertEqual(result['t90_s'],3.)
        self.assertEqual(result['final_coverage'],.5)
        self.assertEqual(result['run_status'],'complete')
        short = score(self.ref,data,20.)
        self.assertIsNone(short['final_coverage'])
        self.assertEqual(short['run_status'],'incomplete')

    def test_timeout_without_target_and_missing_start(self):
        data=[event(0,False),event(1,True),event(2,grid([[0,80]])),event(3,True)]
        self.assertIsNone(score(self.ref,data,2.)['t90_s'])
        result=score(self.ref,data[1:],2.)
        self.assertIn('start_transition_missing',result['incomplete_reasons'])

    def test_reference_integrity(self):
        ref = Reference.load(HYBRID/'example_reference')
        self.assertEqual(ref.x.size,ref.metadata['eligible_count'])
