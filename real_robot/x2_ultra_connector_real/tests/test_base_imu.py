import copy
from dataclasses import replace
from types import SimpleNamespace as Obj
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from x2_kinematics.aimdk_bridge.base_monitor import StaticBaseImu
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from tests.test_joint_panel import setup,NOW,SOURCE
from tests.test_aimdk_bridge import message,Q
from x2_kinematics.aimdk_bridge.protocol import ARM_NAMES,WAIST_NAMES


def imu(angles=(0,20,0),source=SOURCE,gyro=(0,0,0),acc=None):
    r=Rotation.from_euler('xyz',angles,degrees=True)
    x,y,z,w=r.as_quat()
    a=r.as_matrix().T@np.array([0.,0.,9.81]) if acc is None else np.asarray(acc,float)
    sec,nano=divmod(source,1_000_000_000)
    return Obj(header=Obj(stamp=Obj(sec=sec,nanosec=nano),frame_id='base_link'),
        orientation=Obj(w=w,x=x,y=y,z=z),linear_acceleration=Obj(x=a[0],y=a[1],z=a[2]),
        angular_velocity=Obj(x=gyro[0],y=gyro[1],z=gyro[2]))


class BaseImuTests(unittest.TestCase):
    def warmed_monitor(self):
        monitor=StaticBaseImu({})
        for i in range(270):
            monitor.update(imu(source=SOURCE+i*4_000_000),NOW+i*4_000_000,SOURCE+i*4_000_000)
        return monitor,269*4_000_000

    def test_short_moderate_motion_spike_does_not_reset_ready(self):
        monitor,offset=self.warmed_monitor()
        monitor.update(imu(source=SOURCE+offset+4_000_000,gyro=(.04,0,0)),NOW+offset+4_000_000,SOURCE+offset+4_000_000)
        status=monitor.status(NOW+offset+4_000_000,SOURCE+offset+4_000_000)
        self.assertTrue(status['ready'])
        self.assertLess(status['angular_speed_filtered_rad_s'],.03)
        self.assertAlmostEqual(status['angular_speed_rad_s'],.04)

    def test_sustained_motion_and_large_raw_excursion_still_reject(self):
        monitor,offset=self.warmed_monitor()
        for i in range(1,60):
            monitor.update(imu(source=SOURCE+offset+i*4_000_000,gyro=(.06,0,0)),NOW+offset+i*4_000_000,SOURCE+offset+i*4_000_000)
        self.assertFalse(monitor.good)
        self.assertIn('持续超限',monitor.last_rejection['reason'])
        monitor,offset=self.warmed_monitor()
        monitor.update(imu(source=SOURCE+offset+4_000_000,gyro=(.2,0,0)),NOW+offset+4_000_000,SOURCE+offset+4_000_000)
        self.assertFalse(monitor.good)
        self.assertEqual(monitor.last_rejection['metrics']['angular_speed_rad_s'],.2)

    def test_rewarm_ready_is_separate_from_fresh_running_validity(self):
        monitor,offset=self.warmed_monitor()
        offset+=200_000_000
        monitor.update(imu(source=SOURCE+offset),NOW+offset,SOURCE+offset)
        status=monitor.status(NOW+offset,SOURCE+offset)
        self.assertFalse(status['ready'])
        self.assertTrue(status['tracking_valid'])
        self.assertEqual(status['reason'],'等待骨盆持续稳定')
        self.assertFalse(monitor.status(NOW+offset+200_000_000,SOURCE+offset+200_000_000)['tracking_valid'])

    def test_running_controller_does_not_fault_only_because_warmup_counter_reset(self):
        engine,store,plant=setup('web')
        engine.cfg['panel_base_motion_guard_enabled']=True
        engine.base_monitor=StaticBaseImu(engine.cfg,engine.model.nominal_pelvis_imu_rotation())
        for i in range(270):
            now,source=NOW+i*4_000_000,SOURCE+i*4_000_000
            engine.base_feedback(imu(source=source),now,source)
            plant.step(.004,now,source)
        store.submit(dict(op='arm',client_id='operator'),now)
        engine.step(now,source,lambda plan:None)
        self.assertEqual(engine.control.state,'armed')
        engine.base_monitor.stable_since=now
        now+=20_000_000;source+=20_000_000
        engine.base_feedback(imu(source=source),now,source);plant.step(.02,now,source)
        self.assertFalse(engine.base_monitor.status(now,source)['ready'])
        engine.step(now,source,lambda plan:None)
        self.assertEqual(engine.control.state,'armed')
        self.assertIsNone(engine.control.fault)
        # A severe raw excursion still faults directly in the IMU callback,
        # even when good samples arrive again before the next control tick.
        now+=4_000_000;source+=4_000_000
        engine.base_feedback(imu(source=source,gyro=(.2,0,0)),now,source)
        self.assertEqual(engine.control.state,'fault')
        self.assertIn('明显超限',engine.control.fault)

    def test_disabled_motion_gate_tracks_orientation_despite_swing(self):
        config={'panel_base_motion_guard_enabled':False}
        monitor=StaticBaseImu(config)
        monitor.update(imu(gyro=(.5,0,0),acc=(12,0,1.2)),NOW,SOURCE)
        status=monitor.status(NOW,SOURCE)
        self.assertTrue(status['ready'])
        self.assertTrue(status['tracking_valid'])
        self.assertFalse(status['motion_guard_enabled'])
        self.assertTrue(status['motion_warnings'])
        expected=Rotation.from_euler('y',20,degrees=True).as_matrix().T@[0,0,-9.81]
        np.testing.assert_allclose(monitor.gravity,expected,atol=1e-12)
        self.assertFalse(monitor.status(NOW+200_000_000,SOURCE+200_000_000)['tracking_valid'])
        bad=imu(source=SOURCE+4_000_000);bad.orientation.w=float('nan')
        monitor.update(bad,NOW+4_000_000,SOURCE+4_000_000)
        self.assertFalse(monitor.good)
        for value in ('false',0,None):
            with self.assertRaises(ValueError):StaticBaseImu({'panel_base_motion_guard_enabled':value})

    def test_disabled_motion_gate_keeps_controller_armed_but_marks_estimate_diagnostic(self):
        engine,store,plant=setup('web')
        engine.base_monitor=StaticBaseImu(engine.cfg)
        engine.base_feedback(imu(),NOW,SOURCE);plant.step(.004,NOW,SOURCE)
        store.submit(dict(op='arm',client_id='operator'),NOW)
        engine.step(NOW,SOURCE,lambda plan:None)
        now,source=NOW+20_000_000,SOURCE+20_000_000
        engine.base_feedback(imu(source=source,gyro=(.5,0,0),acc=(0,0,15)),now,source)
        plant.step(.02,now,source);engine.step(now,source,lambda plan:None)
        self.assertEqual(engine.control.state,'armed')
        state=engine.snapshot(now,source)
        self.assertIn('base_motion_estimate_diagnostic_only',state['quality']['reasons'])
        self.assertFalse(state['quality']['physical_assumptions_confirmed'])
        engine.base_feedback(imu((0,60,0),source=source+4_000_000),now+4_000_000,source+4_000_000)
        self.assertEqual(engine.control.state,'fault')
        self.assertIn('倾角',engine.control.fault)

    def test_gravity_uses_inverse_rotation_and_handles_tilt_and_yaw(self):
        for angles in ((0,20,0),(10,-20,35),(-15,12,-70)):
            monitor=StaticBaseImu({})
            monitor.update(imu(angles),NOW,SOURCE)
            expected=Rotation.from_euler('xyz',angles,degrees=True).as_matrix().T@np.array([0.,0.,-9.81])
            np.testing.assert_allclose(monitor.gravity,expected,atol=1e-12)
            self.assertTrue(monitor.good)

    def test_mount_rotation_is_applied_exactly_once(self):
        mount=Rotation.from_euler('z',90,degrees=True).as_matrix()
        monitor=StaticBaseImu({},mount)
        monitor.update(imu(),NOW,SOURCE)
        expected=mount@Rotation.from_euler('y',20,degrees=True).as_matrix().T@np.array([0.,0.,-9.81])
        np.testing.assert_allclose(monitor.gravity,expected,atol=1e-12)
        with self.assertRaises(ValueError):StaticBaseImu({},np.diag([1,1,-1]))

    def test_tilted_stationary_base_warms_up_and_stale_data_expires(self):
        m=StaticBaseImu({})
        for i in range(270):
            m.update(imu(source=SOURCE+i*4_000_000),NOW+i*4_000_000,SOURCE+i*4_000_000)
        self.assertTrue(m.status(NOW+1_076_000_000,SOURCE+1_076_000_000)['ready'])
        self.assertFalse(m.status(NOW+1_276_000_000,SOURCE+1_276_000_000)['ready'])
        m.update(imu(source=SOURCE+1_280_000_000),NOW+1_280_000_000,SOURCE+1_280_000_000)
        self.assertFalse(m.status(NOW+1_280_000_000,SOURCE+1_280_000_000)['ready'])

    def test_swing_inconsistent_acceleration_large_tilt_and_nan_are_rejected(self):
        cases=[imu(gyro=(.2,0,0)),imu(acc=(0,0,15)),imu(acc=(0,0,9.81)),imu((0,60,0))]
        bad=imu();bad.orientation.w=float('nan');cases.append(bad)
        for message in cases:
            m=StaticBaseImu({});m.update(message,NOW,SOURCE)
            self.assertFalse(m.good)
            self.assertFalse(m.status(NOW,SOURCE)['ready'])

    def test_full_model_gravity_matches_independent_reduced_model_at_tilt(self):
        engine,_,plant=setup('web')
        waist=np.array([.1,-.05,.08]);engine.model.set_waist(waist)
        m=StaticBaseImu({});m.update(imu((10,20,30)),NOW,SOURCE)
        before_mass,_=engine.model.terms(plant.q,np.zeros(14));before_pose=engine.model.pose(plant.q,'left')
        engine.model.set_base_gravity(m.gravity)
        reduced=PinocchioDynamics(waist_reference_rad=waist)
        reduced.model.gravity.linear=m.gravity
        np.testing.assert_allclose(engine.model.gravity(plant.q),reduced.gravity(plant.q),atol=1e-11)
        after_mass,_=engine.model.terms(plant.q,np.zeros(14))
        np.testing.assert_allclose(before_mass,after_mass,atol=1e-12)
        np.testing.assert_allclose(before_pose,engine.model.pose(plant.q,'left'),atol=1e-12)
        np.testing.assert_allclose(engine.model.nominal_pelvis_imu_rotation(),np.eye(3),atol=1e-12)
        with self.assertRaises(ValueError):engine.model.set_base_gravity([0,0,0])

    def test_engine_updates_gravity_and_allows_stable_tilt_without_hardware(self):
        engine,store,plant=setup('web')
        engine.base_monitor=StaticBaseImu(engine.cfg,engine.model.nominal_pelvis_imu_rotation())
        for i in range(270):
            now,source=NOW+i*4_000_000,SOURCE+i*4_000_000
            engine.base_feedback(imu(source=source),now,source)
            plant.step(.004,now,source)
        self.assertTrue(engine.snapshot(now,source)['base_imu']['ready'])
        store.submit(dict(op='start_control',client_id='a'),now)
        sent=[];engine.step(now,source,sent.append)
        self.assertEqual(engine.control.state,'armed')
        self.assertEqual(len(sent),1)
        self.assertEqual(engine.motor_commands_sent,0)
        np.testing.assert_allclose(engine.model.model.gravity.linear,engine.base_monitor.gravity)

    def test_fault_hold_position_is_not_recaptured_on_repeated_failure(self):
        engine,store,plant=setup('web');plant.step(.004,NOW,SOURCE)
        store.submit(dict(op='start_control',client_id='a'),NOW);engine.step(NOW,SOURCE,lambda p:None)
        engine.control.fail('first');held=engine.control.position.copy()
        engine.control.feedback(replace(engine.control.sample,q=engine.control.sample.q+.01),engine.control.gravity)
        engine.control.fail('second')
        np.testing.assert_array_equal(engine.control.position,held)
        self.assertEqual(engine.control.fault,'first')

    def test_tilt_correction_removes_gravity_residual_from_virtual_force(self):
        correct,_,_=setup('web');wrong,_,_=setup('web')
        m=StaticBaseImu({});m.update(imu((8,20,15)),NOW,SOURCE)
        correct.model.set_base_gravity(m.gravity)
        waist=np.array([.1,-.05,.08]);correct.model.set_waist(waist)
        torque=correct.model.gravity(Q)
        for i in range(30):
            now,source=NOW+i*4_000_000,SOURCE+i*4_000_000
            for engine in (correct,wrong):
                engine.waist_feedback(message(WAIST_NAMES,waist,ns=source),now,source)
                engine.arm_feedback(message(ARM_NAMES,Q,torque=torque,ns=source),now,source)
        np.testing.assert_allclose([a['wrench'] for a in correct.wrench['arms'].values()],0,atol=1e-9)
        self.assertGreater(np.max(np.abs([a['wrench'] for a in wrong.wrench['arms'].values()])),.1)


if __name__=='__main__':unittest.main()
