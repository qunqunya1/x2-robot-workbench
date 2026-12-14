import time
import unittest
from types import SimpleNamespace as Obj
import numpy as np
from tests.test_joint_panel import setup,NOW,SOURCE
from x2_kinematics.aimdk_bridge.gripper import GripperFeedback,build_gripper_command,normalized


def feedback(source=SOURCE):
    return Obj(header=Obj(stamp=Obj(sec=source//1_000_000_000,nanosec=source%1_000_000_000)),
        left_hand_type=Obj(value=2),right_hand_type=Obj(value=2),
        left_hands=[Obj(name='left_claw_joint',position=.3,state=0,faultcode=0)],
        right_hands=[Obj(name='right_claw_joint',position=.7,state=0,faultcode=0)])


class Array:
    def __init__(self):self.header=Obj(stamp=Obj(sec=0,nanosec=0),sequence=0)


class GripperTests(unittest.TestCase):
    def test_selected_side_only_and_normalized_drive_fields(self):
        msg=build_gripper_command(Array,Obj,Obj,'left',.6,SOURCE)
        self.assertEqual(msg.left_hand_type.value,2)
        self.assertEqual(msg.right_hand_type.value,0)
        self.assertEqual(msg.right_hands,[])
        self.assertEqual(msg.left_hands[0].position,.6)
        self.assertEqual(msg.left_hands[0].effort,.2)
        right=build_gripper_command(Array,Obj,Obj,'right',.2,SOURCE)
        self.assertEqual(right.left_hands,[]);self.assertEqual(right.right_hand_type.value,2)

    def test_invalid_opening_or_drive_is_rejected(self):
        for v in (True,float('nan'),-.01,1.01,'0.5',None):
            with self.assertRaises(ValueError):normalized(v)
        with self.assertRaises(ValueError):build_gripper_command(Array,Obj,Obj,'left',.5,SOURCE,drive={'effort':2})

    def test_feedback_fault_type_and_timeout(self):
        monitor=GripperFeedback();msg=feedback();monitor.update(msg,NOW,SOURCE)
        self.assertTrue(monitor.status(NOW,SOURCE)['sides']['left']['ready'])
        self.assertFalse(monitor.status(NOW+600_000_000,SOURCE+600_000_000)['sides']['left']['ready'])
        with self.assertRaises(ValueError):monitor.require('left',.5,NOW+600_000_000,SOURCE+600_000_000)
        msg=feedback(SOURCE+4_000_000);msg.right_hands[0].faultcode=1;monitor.update(msg,NOW+4_000_000,SOURCE+4_000_000)
        self.assertTrue(monitor.status(NOW+4_000_000,SOURCE+4_000_000)['sides']['left']['ready'])
        with self.assertRaises(ValueError):monitor.require('right',.5,NOW+4_000_000,SOURCE+4_000_000)

    def test_no_initial_output_and_explicit_command_does_not_arm_the_arms(self):
        e,s,p=setup('web');sent=[];e.gripper_transport=lambda *args:sent.append(args)
        p.step(.004,NOW,SOURCE);e.step(NOW,SOURCE,lambda p:None)
        self.assertEqual(sent,[])
        s.submit(dict(op='gripper_target',client_id='a',side='left',opening=.8,sequence=1),NOW)
        e.step(NOW,SOURCE,lambda p:None)
        self.assertEqual(sent[0][:2],('left',.8));self.assertIsNone(e.control)
        self.assertNotIn('right',e.gripper_last_targets)
        self.assertEqual(e.motor_commands_sent,0);self.assertEqual(e.gripper_commands_sent,0)

    def test_sequence_side_coalescing_and_other_arm_owner(self):
        e,s,p=setup('web')
        for sequence,opening in ((1,.2),(2,.4)):
            s.submit(dict(op='gripper_target',client_id='a',side='left',opening=opening,sequence=sequence),NOW)
        self.assertEqual(len(s.pending),1);self.assertEqual(s.pending[0]['opening'],.4)
        with self.assertRaises(ValueError):s.submit(dict(op='gripper_target',client_id='a',side='left',opening=.5,sequence=1),NOW)
        s.set_owner('another',NOW)
        with self.assertRaises(ValueError):s.submit(dict(op='gripper_target',client_id='a',side='left',opening=.5,sequence=3),NOW)

    def test_observe_mode_cannot_send_gripper_commands(self):
        e,s,p=setup('observe')
        with self.assertRaises(ValueError):s.submit(dict(op='gripper_target',client_id='a',side='left',opening=.5,sequence=1),NOW)

    def test_cached_feedback_expires_without_mutating_snapshot(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE);s.write(e.snapshot(NOW,SOURCE))
        s.updated_ns=time.monotonic_ns()-700_000_000
        self.assertFalse(s.read()['grippers']['sides']['left']['ready'])
        self.assertTrue(s.snapshot['grippers']['sides']['left']['ready'])


if __name__=='__main__':unittest.main()
