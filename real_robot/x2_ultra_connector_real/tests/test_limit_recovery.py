import unittest
from types import SimpleNamespace
import numpy as np

from tests.test_joint_panel import setup,NOW,SOURCE
from tests.test_aimdk_bridge import Q,message
from x2_kinematics.aimdk_bridge.protocol import ARM_NAMES,WAIST_NAMES
from x2_kinematics.aimdk_bridge.joint_panel_control import JointPanelControl,admissible_start


class LimitRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.engine,self.store,_=setup('web')
        self.model=self.engine.model
        self.q=Q.copy();self.q[1]=self.model.lower[1]-.04;self.q[8]=self.model.upper[8]+.03

    def feedback(self,control,q,step=0):
        sample=SimpleNamespace(q=q.copy(),dq=np.zeros(14),torque=np.zeros(14),
            received_ns=NOW+step*4_000_000,source_ns=SOURCE+step*4_000_000)
        control.feedback(sample,self.model.gravity(q))

    def control(self):
        c=JointPanelControl(self.model,self.engine.cfg);self.feedback(c,self.q);c.arm(NOW,SOURCE);return c

    def test_first_command_holds_measured_outside_pose_without_clamping(self):
        c=self.control();p=c.step(NOW,SOURCE)
        self.assertIsNone(c.fault)
        np.testing.assert_array_equal(p.target,self.q)
        np.testing.assert_array_equal(c.goal,self.q)
        np.testing.assert_array_equal(p.extra,np.zeros(14))

    def test_start_envelope_is_small_and_only_for_selected_joints(self):
        self.assertTrue(admissible_start(self.model,self.engine.cfg,self.q))
        for index in (0,1,8):
            q=self.q.copy();q[index]=self.model.lower[index]-.1
            self.assertFalse(admissible_start(self.model,self.engine.cfg,q))
        cfg=dict(self.engine.cfg,panel_limit_recovery_margin_rad=0.)
        self.assertFalse(admissible_start(self.model,cfg,self.q))
        c=JointPanelControl(self.model,cfg);self.feedback(c,self.q)
        with self.assertRaisesRegex(ValueError,'outside control limits'):c.arm(NOW,SOURCE)

    def test_outward_targets_rejected_but_partial_manual_recovery_accepted(self):
        c=self.control();q=self.q.copy();q[1]+=.01;q[8]-=.01;c.target(q)
        for index,delta in ((1,-.001),(8,.001)):
            outward=self.q.copy();outward[index]+=delta
            with self.assertRaisesRegex(ValueError,'outside joint limits'):c.target(outward)

    def test_outward_actual_drift_faults_and_latches(self):
        c=self.control();q=self.q.copy();q[1]-=.004;self.feedback(c,q,1)
        c.step(NOW+4_000_000,SOURCE+4_000_000)
        self.assertEqual(c.state,'fault')
        with self.assertRaisesRegex(ValueError,'Latched fault'):c.arm(NOW+4_000_000,SOURCE+4_000_000)

    def test_partial_recovery_cannot_be_commanded_back_outward(self):
        c=self.control();q=self.q.copy();q[1]+=.02;c.target(q)
        for i in range(1,101):
            self.feedback(c,c.position,i);c.step(NOW+i*4_000_000,SOURCE+i*4_000_000)
        self.assertGreater(c.position[1],self.q[1])
        self.assertLess(c.position[1],self.model.lower[1])
        with self.assertRaisesRegex(ValueError,'outside joint limits'):c.target(self.q)

    def test_normal_measured_bounds_return_after_reentry(self):
        c=self.control();q=self.q.copy();q[1]=self.model.lower[1]+.01
        self.feedback(c,q,1);c._fresh(NOW+4_000_000,SOURCE+4_000_000)
        q[1]=self.model.lower[1]-.001;self.feedback(c,q,2)
        c.step(NOW+8_000_000,SOURCE+8_000_000)
        self.assertEqual(c.state,'fault')

    def test_reference_moves_inward_with_speed_and_acceleration_limits(self):
        c=self.control();goal=self.q.copy();goal[1]=self.model.lower[1]+.03;goal[8]=self.model.upper[8]-.03;c.target(goal)
        old=self.q.copy();old_velocity=np.zeros(14)
        for i in range(1,1601):
            self.feedback(c,old,i)
            p=c.step(NOW+i*4_000_000,SOURCE+i*4_000_000)
            self.assertIsNone(c.fault)
            self.assertGreaterEqual(p.target[1],old[1]-1e-12)
            self.assertLessEqual(p.target[8],old[8]+1e-12)
            self.assertLessEqual(np.max(np.abs(p.velocity)),c.vmax+1e-12)
            self.assertLessEqual(np.max(np.abs(p.velocity-old_velocity))/.004,c.amax+1e-9)
            old,old_velocity=p.target.copy(),p.velocity.copy()
        self.assertTrue(np.all(old>=self.model.lower));self.assertTrue(np.all(old<=self.model.upper))
        backward=old.copy();backward[1]=self.model.lower[1]-.001
        with self.assertRaises(ValueError):c.target(backward)

    def test_web_takeover_uses_current_pose_and_can_arm_with_recovery(self):
        self.engine.waist_feedback(message(WAIST_NAMES,np.zeros(3),ns=SOURCE),NOW,SOURCE)
        self.engine.arm_feedback(message(ARM_NAMES,self.q,ns=SOURCE),NOW,SOURCE)
        checks={c['key']:c['ok'] for c in self.engine.startup_checks(NOW,SOURCE)}
        self.assertTrue(checks['limits'])
        self.store.submit(dict(op='start_control',client_id='a'),NOW)
        sent=[];self.engine.step(NOW,SOURCE,sent.append)
        self.assertEqual(len(sent),1)
        np.testing.assert_array_equal(sent[0].target,self.q)
        self.assertEqual(self.engine.motor_commands_sent,0)


if __name__=='__main__':unittest.main()
