import hashlib
import json
import math
from array import array
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest

import numpy as np
import yaml

HYBRID = Path(__file__).resolve().parents[1]/'hybrid'
sys.path.insert(0, str(HYBRID))
from site_keepout import MaskReadiness, read_policy, write_mask


def frozen(root, scene):
    shape = (80,100)
    roi = np.ones(shape, dtype=bool)
    no_go = np.zeros_like(roi)
    no_go[48:57,68:74] = True
    excluded = np.zeros_like(roi)
    excluded[50,27] = True
    floor = roi & ~no_go & ~excluded
    floor[39:41,56:60] = False
    np.savez_compressed(root/'reference.npz', roi=roi,no_go=no_go,reviewed_unknown=excluded,known_free=floor)
    (root/'reference.json').write_text(json.dumps(dict(frame_id='world',origin=[-10,-8],resolution=.2,
        shape=list(shape),pcd_sha256=scene['pcd_sha256'],robot_starts={r:scene[r][:2] for r in ('robot1','robot2')},
        reference_npz_sha256=hashlib.sha256((root/'reference.npz').read_bytes()).hexdigest())))


class SiteKeepout(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.scene = dict(robot1=[-2.1,-4.7,math.pi/2],robot2=[2.3,-4.,-.64],pcd_sha256='a'*64)
        frozen(self.root,self.scene)

    def load(self, robot, policy):
        data = read_policy(self.root,self.scene,policy)
        file, expected = write_mask(self.root,robot,data,self.scene[robot],
                                    dict(front=.7,rear=.2,half_width=.3),.05)
        profile = yaml.safe_load(file.read_text())
        self.assertEqual(profile['origin'][2],0.)
        header, dims, maxval, raw = (self.root/profile['image']).read_bytes().split(b'\n',3)
        self.assertEqual((header,maxval),(b'P5',b'255'))
        w,h = map(int,dims.split())
        occ = np.where(np.frombuffer(raw,np.uint8).reshape(h,w)[::-1],0,100).astype(np.int8)
        self.assertTrue((occ[[0,-1],:]==100).all() and (occ[:,[0,-1]]==100).all())
        msg = NS(header=NS(frame_id='map'),info=NS(width=w,height=h,resolution=.2,
                 origin=NS(position=NS(x=profile['origin'][0],y=profile['origin'][1],z=0.),
                           orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=array('b',occ.tobytes()))
        checker = MaskReadiness({robot:expected},self.scene)
        checker.mask(robot,msg)
        return checker,msg

    def test_rotations_and_priors(self):
        for robot in ('robot1','robot2'):
            with self.subTest(robot=robot):
                reviewed,_ = self.load(robot,'reviewed')
                strict,_ = self.load(robot,'known_floor')
                for checker in (reviewed,strict):
                    self.assertTrue(checker.position_ok(robot,self.scene[robot][:2]))
                    self.assertFalse(checker.position_ok(robot,(4.2,2.4)))  # no_go
                    self.assertFalse(checker.position_ok(robot,(-4.5,2.1))) # surveyed exclusion
                    self.assertFalse(checker.position_ok(robot,(-32,10)))  # beyond grid
                self.assertTrue(reviewed.position_ok(robot,(1.6,0.)))
                self.assertFalse(strict.position_ok(robot,(1.6,0.)))

    def test_gate_verifies_outputs_and_consumers(self):
        robot = 'robot1'
        checker,msg = self.load(robot,'reviewed')
        self.assertFalse(checker.info_ok[robot] or checker.connections[robot])
        checker.info(robot,NS(type=0,base=0.,multiplier=1.,filter_mask_topic='/robot2/keepout_filter_mask'))
        self.assertFalse(checker.info_ok[robot])
        checker.info(robot,NS(type=0,base=0.,multiplier=1.,filter_mask_topic='/robot1/keepout_filter_mask'))
        self.assertTrue(checker.info_ok[robot])
        endpoints = [NS(node_name=k,node_namespace='/robot1/'+k) for k in ('local_costmap','global_costmap')]
        node = NS(get_subscriptions_info_by_topic=lambda t:endpoints,count_publishers=lambda t:1)
        checker.check_connections(node)
        self.assertTrue(checker.connections[robot])
        endpoints.pop()
        checker.check_connections(node)
        self.assertFalse(checker.connections[robot])
        msg.data[0] = 0
        checker.mask(robot,msg)
        self.assertFalse(checker.position_ok(robot,self.scene[robot][:2]))

    def test_refuse_mismatched_inputs(self):
        with self.assertRaisesRegex(ValueError,'PCD'):
            read_policy(self.root,dict(self.scene,pcd_sha256='b'*64),'reviewed')
        with self.assertRaisesRegex(ValueError,'robot1'):
            read_policy(self.root,dict(self.scene,robot1=[0,0,0]),'reviewed')
        with self.assertRaisesRegex(ValueError,'same frozen review'):
            read_policy(self.root,dict(self.scene,model='reviewed_site_2d',reference_npz_sha256='b'*64),'reviewed')
        (self.root/'reference.npz').write_bytes(b'wrong')
        with self.assertRaisesRegex(ValueError,'checksum'):
            read_policy(self.root,self.scene,'reviewed')
