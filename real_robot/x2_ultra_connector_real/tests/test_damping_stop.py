import unittest
import numpy as np
from x2_kinematics.aimdk_bridge.dashboard import PanelStore,telemetry
from x2_kinematics.aimdk_bridge.damping_stop import NAMES,damping_plan,group_command
from x2_kinematics.aimdk_bridge.body_panel_control import KP,BodyPanelControl,GROUPS
from tests.test_joint_panel import setup,NOW,SOURCE
from tests.test_aimdk_bridge import Array,Joint


class DampingStopTests(unittest.TestCase):
    def test_all_31_joints_are_pure_damping_even_with_bad_position(self):
        self.assertEqual(sum(map(len,NAMES.values())),31)
        for group,names in NAMES.items():
            p=damping_plan(group,np.full(len(names),np.nan))
            for field in ('kp','velocity','extra'):np.testing.assert_array_equal(p[field],0)
            self.assertTrue(np.all(p['kd']>0))
            msg=group_command(Array,Joint,group,p,SOURCE,0)
            self.assertEqual([j.name for j in msg.joints],list(names))
            self.assertTrue(all(j.stiffness==0 and j.effort==0 and j.velocity==0 for j in msg.joints))

    def test_stop_overrides_other_owner_and_full_queue(self):
        store=PanelStore('a',True);store.set_owner('other',NOW)
        store.pending.extend([dict(op='body_zero',client_id='other')]*8)
        store.submit(dict(op='emergency_stop',client_id='stopper'),NOW)
        self.assertTrue(store.emergency.is_set());self.assertEqual(store.drain(),[])
        self.assertIsNone(store.owner)
        for op in ('body_zero','body_hold','start_control','hold','targets','cartesian_targets','joint_gains','gripper_target'):
            with self.assertRaises(ValueError):store.submit(dict(op=op,client_id='other'),NOW)

    def test_stop_cancels_return_and_tracking_even_without_fresh_telemetry(self):
        e,store,plant=setup('web');plant.step(.004,NOW,SOURCE)
        for group,names in GROUPS.items():
            e.body.feedback(group,telemetry(names,np.full(len(names),.8),np.zeros(len(names)),np.full(len(names),3.),SOURCE),NOW,SOURCE)
        e.body.start(NOW,SOURCE)
        store.submit(dict(op='start_control',client_id='owner'),NOW)
        e.step(NOW,SOURCE,lambda p:None)
        self.assertIsNotNone(e.control)
        groups=[];regular=[]
        e.damping_transport=lambda g,t:groups.append(set(g))
        store.submit(dict(op='emergency_stop',client_id='another'),NOW)
        e.step(NOW+10**9,SOURCE+10**9,regular.append)
        self.assertEqual(regular,[])
        self.assertFalse(e.body.active);self.assertEqual(e.body.phase,'damping')
        self.assertIsNone(e.control);self.assertEqual(groups[-1],set(NAMES))
        self.assertFalse(e.snapshot(NOW,SOURCE)['can_arm'])

    def test_reset_keeps_damping_and_never_resumes_old_goal(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE)
        e.damping_transport=lambda g,t:None
        s.submit(dict(op='emergency_stop',client_id='x'),NOW)
        e.step(NOW,SOURCE,lambda p:None)
        s.submit(dict(op='emergency_reset',client_id='x'),NOW)
        e.step(NOW,SOURCE,lambda p:None)
        self.assertFalse(s.emergency.is_set())
        self.assertIsNone(e.control);self.assertFalse(e.body.active)
        self.assertEqual(e.damping_groups,set(NAMES))

    def test_body_gains_strictly_below_80(self):
        for value in KP.values():self.assertTrue(np.all(value<80))

    def test_old_reset_cannot_clear_a_new_emergency_request(self):
        s=PanelStore('x',True)
        with self.assertRaises(ValueError):s.submit(dict(op='emergency_reset',client_id='a'),NOW)
        s.submit(dict(op='emergency_stop',client_id='a'),NOW)
        s.submit(dict(op='emergency_reset',client_id='a'),NOW)
        old=s.drain()[0]
        s.submit(dict(op='emergency_stop',client_id='b'),NOW)
        with self.assertRaises(ValueError):s.reset_emergency(old['emergency_generation'])
        self.assertTrue(s.emergency.is_set())


if __name__=='__main__':unittest.main()
