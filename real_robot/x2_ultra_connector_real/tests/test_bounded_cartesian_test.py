import copy
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import bounded_cartesian_test as module


class FakePanel:
    def __init__(self):
        self.owner=None;self.blocked=False;self.messages=[];self.active=False
        self.pose=np.eye(4);self.pose[:3,:3]=Rotation.from_euler('y',30,degrees=True).as_matrix()
        self.targets={s:self.pose.copy() for s in ('left','right')}
    def state(self):
        return dict(instance_id='fixture',control_owner=self.owner,can_arm=not self.blocked,
            startup_checks=[dict(ok=not self.blocked,key='limits')],selected_control_mode='cartesian',
            waist_feedback=dict(stationary=True),control_state='armed' if self.active else 'fault',
            fault=None if self.active else 'historical_velocity_fault',
            cartesian_pose=dict(fresh=True,arms={s:dict(actual=dict(torso_from_flange=T.tolist()),
                target=dict(torso_from_flange=T.tolist())) for s,T in self.targets.items()}),
            cartesian=dict(live=dict(drag_enabled=False,started_ns=1,reference_generation=1)))
    def send(self,message):
        self.messages.append(copy.deepcopy(message))
        if message['op']=='arm':self.owner=module.CLIENT;self.active=True
        if message['op']=='hold':self.owner=None;self.active=False
        if message['op']=='cartesian_targets':
            for side,v in message['offsets'].items():self.targets[side][:3,3]=self.pose[:3,:3]@v[:3]


class Clock:
    def __init__(self):self.t=0.
    def now(self):self.t+=.01;return self.t
    def sleep(self,seconds):self.t+=seconds


class BoundedCartesianTestTests(unittest.TestCase):
    def test_dry_run_and_blocked_takeover_send_nothing(self):
        p=FakePanel();result=module.run(p,'fixture','left')
        self.assertFalse(result['executed']);self.assertEqual(p.messages,[])
        p.blocked=True
        with self.assertRaises(ValueError):module.run(p,'fixture','left',execute=True)
        self.assertEqual(p.messages,[])
    def test_test_preserves_bounds_and_releases_ownership(self):
        p=FakePanel();clock=Clock()
        with patch.object(module.time,'monotonic',clock.now),patch.object(module.time,'sleep',clock.sleep):
            result=module.run(p,'fixture','left',execute=True)
        self.assertTrue(result['completed_without_fault']);self.assertTrue(result['movement_verified'])
        np.testing.assert_allclose(result['actual_displacement_mm'],[0,0,1],atol=1e-12)
        self.assertIsNone(p.owner)
        self.assertEqual([m['op'] for m in p.messages].count('arm'),1)
        self.assertEqual([m['op'] for m in p.messages].count('cartesian_targets'),1)
        self.assertEqual(p.messages[-1]['op'],'hold')
        self.assertTrue(all(m['op'] in module.OPS for m in p.messages))
    def test_never_accepts_downward_large_or_wrong_instance_motion(self):
        p=FakePanel()
        for delta in (-1.,2.,float('nan')):
            with self.assertRaises(ValueError):module.run(p,'fixture','left',delta,execute=True)
        with self.assertRaises(ValueError):module.run(p,'other','left',execute=True)
        self.assertEqual(p.messages,[])


if __name__=='__main__':unittest.main()
