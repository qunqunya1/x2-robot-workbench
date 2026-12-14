import time
import unittest
import numpy as np

from tests.test_joint_panel import setup as panel_setup,NOW,SOURCE
from tests.test_aimdk_bridge import message,Q
from x2_kinematics.aimdk_bridge.protocol import WAIST_NAMES,ARM_NAMES


def setup(mode):
    engine,store,cfg=panel_setup(mode)
    # These regression cases explicitly exercise the enabled policy as well
    # as the new disabled policy; the user's live default is now disabled.
    engine.waist_motion_guard_enabled=True
    engine.observer.waist_motion_guard_enabled=True
    return engine,store,cfg


def feed(engine,q,dt=0.,velocity=None):
    now=NOW+round(dt*1e9);source=SOURCE+round(dt*1e9)
    engine.waist_feedback(message(WAIST_NAMES,q,dq=velocity,ns=source),now,source)
    engine.arm_feedback(message(ARM_NAMES,Q,ns=source),now,source)
    return now,source


class WaistRepositionTests(unittest.TestCase):
    def test_disabled_motion_guard_accepts_velocity_spike_and_angle_change(self):
        engine,store,_=setup('web');engine.waist_motion_guard_enabled=False
        engine.observer.waist_motion_guard_enabled=False
        feed(engine,np.zeros(3));store.submit(dict(op='start_control',client_id='a'),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        now,source=feed(engine,np.array([.1,0,0]),.004,velocity=np.array([.2,0,0]))
        self.assertIsNone(engine.control.fault);self.assertEqual(engine.control.state,'armed')
        status=engine.waist_status(now,source)
        self.assertTrue(status['stationary']);self.assertFalse(status['motion_guard_enabled'])
        self.assertTrue(status['valid']);self.assertTrue(status['fresh'])
        np.testing.assert_allclose(engine.model.waist,[.1,0,0])

    def test_disabled_motion_guard_still_rejects_stale_or_invalid_feedback(self):
        engine,_,_=setup('web');engine.waist_motion_guard_enabled=False
        engine.observer.waist_motion_guard_enabled=False
        feed(engine,np.zeros(3))
        self.assertFalse(engine.waist_status(NOW+200_000_000,SOURCE+200_000_000)['stationary'])
        now,source=feed(engine,np.array([np.nan,0,0]),.004)
        self.assertFalse(engine.waist_status(now,source)['valid'])

    def test_idle_reposition_rebases_model_then_waits_for_settling(self):
        engine,_,_=setup('web');engine.waist_settle_s=.5
        feed(engine,np.zeros(3))
        changed=np.array([.01,-.04,.02])
        now,source=feed(engine,changed,.02)
        state=engine.waist_status(now,source)
        self.assertTrue(state['valid']);self.assertTrue(state['fresh'])
        self.assertFalse(state['stationary'])
        np.testing.assert_allclose(engine.observer.waist[0],changed)
        self.assertIsNone(engine.wrench)
        for i in range(1,151):now,source=feed(engine,changed,.02+i*.004)
        self.assertTrue(engine.waist_status(now,source)['stationary'])
        self.assertIsNone(engine.error)
        self.assertEqual(engine.failures['waist_posture_changed_restart_required'],0)
        self.assertEqual(engine.motor_commands_sent,0)

    def test_active_quasistatic_waist_update_rebases_model_without_interrupting_control(self):
        engine,store,_=setup('web');feed(engine,np.zeros(3))
        store.submit(dict(op='start_control',client_id='a'),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        self.assertEqual(engine.control.state,'armed')
        for i in range(1,31):
            now,source=feed(engine,np.array([i*.0001,0,0]),i*.02,velocity=np.array([.005,0,0]))
            store.submit(dict(op='heartbeat',client_id='a'),now)
            engine.step(now,source,lambda p:None)
        self.assertIsNone(engine.control.fault)
        state=engine.waist_status(now,source)
        self.assertTrue(state['valid']);self.assertTrue(state['fresh'])
        self.assertTrue(state['stationary'])
        checks={c['key']:c['ok'] for c in engine.startup_checks(now,source)}
        self.assertTrue(checks['waist']);self.assertTrue(checks['waist_stationary'])
        engine.step(now,source,lambda p:None)
        self.assertEqual(engine.control.state,'armed')
        np.testing.assert_allclose(engine.model.waist,np.array([.003,0,0]))

    def test_active_fast_waist_motion_still_requests_fault_hold(self):
        engine,store,_=setup('web');feed(engine,np.zeros(3))
        store.submit(dict(op='start_control',client_id='a'),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        feed(engine,np.array([.01,0,0]),.004,velocity=np.array([.2,0,0]))
        self.assertEqual(engine.control.fault,'waist_moving_arm_only_model_invalid')
        self.assertEqual(engine.control.state,'fault')

    def test_inconsistent_fast_position_jump_is_not_treated_as_quasistatic(self):
        engine,store,_=setup('web');feed(engine,np.zeros(3))
        store.submit(dict(op='start_control',client_id='a'),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        feed(engine,np.array([.1,0,0]),.004,velocity=np.zeros(3))
        self.assertEqual(engine.control.fault,'waist_moving_arm_only_model_invalid')

    def test_real_feedback_loss_is_distinct_from_pose_change(self):
        engine,_,_=setup('web');feed(engine,np.zeros(3))
        state=engine.waist_status(NOW+200_000_000,SOURCE+200_000_000)
        self.assertFalse(state['fresh'])
        self.assertEqual(state['reason'],'waist_feedback_missing_or_stale')

    def test_cached_waist_freshness_expires_without_mutating_source(self):
        engine,store,_=setup('web');feed(engine,np.zeros(3))
        store.write(engine.snapshot(NOW,SOURCE));store.updated_ns=time.monotonic_ns()-200_000_000
        store.signals={key:(time.monotonic_ns()-200_000_000,payload) for key,(_,payload) in store.signals.items()}
        state=store.read()
        self.assertFalse(state['waist_feedback']['fresh'])
        self.assertTrue(store.snapshot['waist_feedback']['fresh'])
        checks={c['key']:c['ok'] for c in state['startup_checks']}
        self.assertFalse(checks['waist']);self.assertFalse(checks['waist_stationary'])

    def test_fresh_callbacks_do_not_inherit_the_display_snapshot_age(self):
        engine,store,_=setup('web');feed(engine,np.zeros(3))
        store.write(engine.snapshot(NOW,SOURCE))
        store.updated_ns=time.monotonic_ns()-200_000_000
        state=store.read()
        checks={c['key']:c['ok'] for c in state['startup_checks']}
        self.assertTrue(checks['waist']);self.assertTrue(checks['waist_stationary'])
        self.assertTrue(checks['feedback'])
        self.assertGreater(state['feedback_age_ms'],190)
        self.assertLess(state['waist_feedback']['source_age_ms'],50)
        self.assertTrue(store.snapshot['waist_feedback']['fresh'])

    def test_rejected_motion_immediately_overrides_an_old_ready_snapshot(self):
        engine,store,_=setup('web');feed(engine,np.zeros(3))
        store.write(engine.snapshot(NOW,SOURCE))
        feed(engine,np.zeros(3),.004,velocity=np.array([.2,0,0]))
        checks={c['key']:c['ok'] for c in store.read()['startup_checks']}
        self.assertTrue(checks['waist']);self.assertFalse(checks['waist_stationary'])
        self.assertFalse(checks['feedback'])

    def test_frozen_arm_heartbeat_expires_even_if_old_snapshot_was_ready(self):
        engine,store,_=setup('web');feed(engine,np.zeros(3))
        store.write(engine.snapshot(NOW,SOURCE))
        stamp,payload=store.signals['arm']
        store.signals['arm']=(time.monotonic_ns()-200_000_000,payload)
        state=store.read()
        checks={c['key']:c['ok'] for c in state['startup_checks']}
        self.assertFalse(checks['feedback']);self.assertFalse(state['can_arm'])
        self.assertEqual(state['connection'],'stale')

    def test_current_waist_error_is_not_hidden_by_old_start_request(self):
        engine,_,_=setup('web');engine.action_error='旧的启动失败信息'
        now,source=feed(engine,np.zeros(3),velocity=np.array([.2,0,0]))
        state=engine.snapshot(now,source)
        self.assertEqual(state['error'],'waist_moving_arm_only_model_invalid')
        self.assertEqual(state['last_request_error'],'旧的启动失败信息')
        self.assertTrue(state['waist_feedback']['fresh'])
        self.assertFalse(state['waist_feedback']['stationary'])


if __name__=='__main__':unittest.main()
