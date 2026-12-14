import copy
from dataclasses import replace
import unittest
import numpy as np

from tests.test_joint_panel import setup, NOW, SOURCE
from x2_kinematics.aimdk_bridge.cartesian_panel_control import CartesianPanelControl


class PanelTuningTests(unittest.TestCase):
    def command(self, e, s, op, *, now_ns=NOW, source_ns=SOURCE, **fields):
        s.submit(dict(op=op,client_id='operator',**fields),now_ns)
        result=[];e.step(now_ns,source_ns,result.append)
        return result

    def test_pd_can_be_prepared_without_creating_a_controller(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE)
        kp=list(e.cfg['panel_joint_kp']);kd=list(e.cfg['panel_joint_kd'])
        kp[0]=23.;kd[8]=.9
        sent=self.command(e,s,'joint_gains',kp=kp,kd=kd)
        self.assertEqual(e.cfg['panel_joint_kp'][0],23.)
        self.assertEqual(e.cfg['panel_joint_kd'][8],.9)
        self.assertEqual(e.parameter_revision,1)
        self.assertIsNone(e.control);self.assertEqual(sent,[])

    def test_pd_update_is_atomic_bounded_and_slewed_per_joint(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE)
        self.command(e,s,'arm')
        kp=e.control.kp.copy();kd=e.control.kd.copy()
        target=kp.copy();target[0]+=8
        e.control.update_gains(target,kd)
        p.step(.01,NOW+10_000_000,SOURCE+10_000_000)
        plan=e.control.step(NOW+10_000_000,SOURCE+10_000_000)
        self.assertAlmostEqual(plan.kp[0],kp[0]+.8)
        np.testing.assert_array_equal(plan.kp[1:],kp[1:])
        before=e.control.kp_target.copy()
        with self.assertRaises(ValueError):e.control.update_gains(before,np.ones(14)*100)
        np.testing.assert_array_equal(e.control.kp_target,before)
        for invalid in ([True]*14,[True]+[1.]*13,[float('nan')]*14,[-1]*14,[999]*14):
            with self.assertRaises(ValueError):e.control.update_gains(invalid,kd)

    def test_other_client_cannot_edit_active_parameters(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE);self.command(e,s,'arm')
        with self.assertRaises(ValueError):
            s.submit(dict(op='joint_gains',client_id='other',kp=[1]*14,kd=[1]*14),NOW)

    def test_queued_parameters_are_rechecked_after_another_client_arms(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE)
        before=copy.deepcopy(e.cfg['panel_joint_kp'])
        s.submit(dict(op='arm',client_id='first'),NOW)
        s.submit(dict(op='joint_gains',client_id='second',kp=[2]*14,kd=[1]*14),NOW)
        e.step(NOW,SOURCE,lambda plan:None)
        self.assertEqual(e.cfg['panel_joint_kp'],before)
        self.assertEqual(s.lease()[0],'first')
        self.assertIn('另一个网页',e.action_error)

    def test_left_gripper_effort_is_carried_to_transport_only_on_send(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE);sent=[]
        e.gripper_transport=lambda *args:sent.append(args)
        self.assertEqual(sent,[])
        self.command(e,s,'gripper_target',side='left',opening=.7,effort=.61,sequence=1)
        self.assertEqual(sent[0][3]['effort'],.61)
        self.assertEqual(e.gripper_drives['left']['effort'],.61)
        self.assertEqual(e.gripper_drives['right']['effort'],.2)
        self.assertIsNone(e.control)
        def failed(*args):raise RuntimeError('transport not available')
        e.gripper_transport=failed
        self.command(e,s,'gripper_target',side='left',opening=.7,effort=.8,sequence=2)
        self.assertEqual(e.gripper_drives['left']['effort'],.61)
        with self.assertRaises(ValueError):
            s.submit(dict(op='gripper_target',client_id='operator',side='right',opening=.5,effort=1.1,sequence=3),NOW)

    def cartesian(self):
        e,s,p=setup('web');p.external_wrench=np.zeros((2,6));p.step(.004,NOW,SOURCE)
        self.command(e,s,'control_mode',control_mode='cartesian')
        sent=self.command(e,s,'arm')
        self.assertIsInstance(e.control,CartesianPanelControl)
        self.assertEqual(e.control.fault,None)
        return e,s,p,sent

    def test_cartesian_capture_has_zero_initial_error_and_continuous_torque(self):
        e,s,p,sent=self.cartesian();c=e.control
        np.testing.assert_allclose(sent[0].kp,0)
        np.testing.assert_allclose(sent[0].extra-sent[0].kd*p.dq,p.tau,atol=1e-12)
        for side in ('left','right'):
            np.testing.assert_allclose(c.targets[side],e.model.pose(p.q,side) @ np.array(e.flange_config['wrist_from_sensor'][side]),atol=1e-12)
        with self.assertRaises(ValueError):c.target(p.q)

    def test_cartesian_offsets_use_captured_flange_axes_and_reject_atomically(self):
        e,s,p,_=self.cartesian();c=e.control
        offsets={'left':[.01,0,0,0,0,0],'right':[0]*6}
        c.target_offsets(offsets)
        expected=c.anchors['left'][:3,3]+c.anchors['left'][:3,:3] @ [.01,0,0]
        np.testing.assert_allclose(c.goal_poses['left'][:3,3],expected)
        before=copy.deepcopy(c.goal_poses)
        offsets['right'][2]=1.
        with self.assertRaises(ValueError):c.target_offsets(offsets)
        for side in before:np.testing.assert_array_equal(c.goal_poses[side],before[side])

    def test_mode_switch_requires_hold_and_robot_cartesian_is_disabled(self):
        e,s,p,_=self.cartesian()
        self.command(e,s,'control_mode',control_mode='joint')
        self.assertEqual(e.selected_control_mode,'cartesian')
        self.command(e,s,'hold');self.command(e,s,'control_mode',control_mode='joint')
        self.assertEqual(e.selected_control_mode,'joint')
        self.assertEqual(e.control.mode,'cartesian')  # Original mode still maintains hold.
        self.command(e,s,'arm');self.assertEqual(e.control.mode,'joint')
        self.command(e,s,'hold');e.backend='robot'
        self.command(e,s,'control_mode',control_mode='cartesian')
        self.assertEqual(e.selected_control_mode,'joint')
        self.assertIn('本地演示',e.action_error)

    def test_cartesian_invalid_task_gain_does_not_change_either_arm(self):
        e,s,p,_=self.cartesian();c=e.control
        before=c.stiffness_target.copy()
        bad=before.copy();bad[1,5]=-1
        with self.assertRaises(ValueError):c.update_task_gains(bad,c.damping_target)
        np.testing.assert_array_equal(c.stiffness_target,before)

    def test_cartesian_captures_small_measured_limit_excursion_without_second_gate(self):
        e,s,p=setup('web')
        p.q[8]=np.deg2rad(7.)
        p.home=p.q.copy();p.external_wrench=np.zeros((2,6))
        p.step(.004,NOW,SOURCE)
        self.command(e,s,'control_mode',control_mode='cartesian')
        self.assertTrue(next(c['ok'] for c in e.startup_checks(NOW,SOURCE) if c['key']=='limits'))
        sent=self.command(e,s,'arm')
        self.assertIsInstance(e.control,CartesianPanelControl)
        self.assertIsNone(e.control.fault)
        self.assertTrue(e.control.diagnostics['valid'])
        np.testing.assert_allclose(sent[0].extra-sent[0].kd*p.dq,p.tau,atol=1e-12)
        for side in ('left','right'):
            np.testing.assert_allclose(e.control.targets[side],e.control.model.pose(p.q,side))
        # The already-configured outward-drift bound is still enforced.
        sample=e.control.sample
        q=sample.q.copy();q[8]+=.004
        bad=replace(sample,q=q,received_ns=NOW+4_000_000,source_ns=SOURCE+4_000_000)
        e.control.feedback(bad,e.model.gravity(q))
        e.control.step(NOW+4_000_000,SOURCE+4_000_000)
        self.assertEqual(e.control.state,'fault')
        self.assertIn('outside control limits',e.control.fault)

    def test_cartesian_heartbeat_hold_and_stale_fault_remove_task_torque(self):
        e,s,p,_=self.cartesian()
        p.step(.02,NOW+20_000_000,SOURCE+20_000_000)
        self.command(e,s,'hold',now_ns=NOW+20_000_000,source_ns=SOURCE+20_000_000)
        self.assertEqual(e.control.state,'holding')
        self.assertTrue(all(np.all(v==0) for v in e.control.offsets.values()))
        plan=e.control.step(NOW+400_000_000,SOURCE+400_000_000)
        self.assertEqual(e.control.state,'fault')
        np.testing.assert_allclose(plan.kp,0)
        np.testing.assert_allclose(plan.extra,np.clip(e.control.gravity,-e.control.extra_limit,e.control.extra_limit))

    def test_drag_round_trip_is_continuous_and_captures_the_moved_pose(self):
        e,s,p,_=self.cartesian();c=e.control
        c.target_offsets({'left':[.01,0,0,0,0,0],'right':[0]*6})
        original=c.anchors['left'].copy();sample=c.sample
        for i in range(1,81):
            now,source=NOW+i*20_000_000,SOURCE+i*20_000_000
            c.feedback(replace(sample,received_ns=now,source_ns=source),e.model.gravity(sample.q))
            before=c.step(now,source)
        self.assertGreater(np.linalg.norm(before.extra-c.gravity*c.scale),1e-3)
        c.set_drag(True,now,source)
        entered=c.step(now,source)
        np.testing.assert_allclose(entered.extra,before.extra,atol=1e-12)
        generation=c.reference_generation
        with self.assertRaises(ValueError):c.target_offsets({'left':[0]*6,'right':[0]*6})
        for j in range(1,101):
            q=sample.q.copy();q[0]+=.05*min(1,j/50)
            at,stamp=now+j*20_000_000,source+j*20_000_000
            c.feedback(replace(sample,q=q,received_ns=at,source_ns=stamp),e.model.gravity(q))
            dragged=c.step(at,stamp)
        self.assertIsNone(c.fault)
        self.assertEqual(c.reference_generation,generation)
        np.testing.assert_allclose(dragged.kp,0)
        np.testing.assert_allclose(dragged.extra,c.gravity*c.scale,atol=1e-12)
        self.assertGreater(np.linalg.norm(c.model.pose(q,'left')[:3,3]-original[:3,3]),.005)
        c.set_drag(False,at,stamp)
        restored=c.step(at,stamp)
        np.testing.assert_allclose(restored.extra,dragged.extra,atol=1e-12)
        for side in ('left','right'):
            np.testing.assert_allclose(c.goal_poses[side],c.model.pose(q,side),atol=1e-12)
            np.testing.assert_allclose(c.offsets[side],0)
        self.assertIsNone(c.fault)

    def test_drag_switch_preserves_owner_rejects_old_targets_and_still_faults_on_stale_data(self):
        e,s,p,_=self.cartesian();c=e.control
        old_reference=f'{c.started_ns}:{c.reference_generation}'
        with self.assertRaises(ValueError):s.submit(dict(op='drag_mode',client_id='other',enabled=True),NOW)
        self.command(e,s,'drag_mode',enabled='true')
        self.assertFalse(c.drag_enabled)
        self.command(e,s,'drag_mode',enabled=True)
        self.assertTrue(c.drag_enabled);self.assertEqual(s.lease()[0],'operator')
        self.command(e,s,'cartesian_rebase')
        self.assertTrue(c.drag_enabled);self.assertIn('关闭',e.action_error)
        self.command(e,s,'drag_mode',enabled=False)
        self.assertFalse(c.drag_enabled)
        self.command(e,s,'cartesian_targets',reference=old_reference,sequence=1,offsets={'left':[.02,0,0,0,0,0],'right':[0]*6})
        self.assertIn('参考已更新',e.action_error)
        np.testing.assert_allclose(c.offsets['left'],0)
        self.command(e,s,'drag_mode',enabled=True)
        c.step(NOW+200_000_000,SOURCE+200_000_000)
        self.assertEqual(c.state,'fault');self.assertFalse(c.drag_enabled)


if __name__=='__main__':unittest.main()
