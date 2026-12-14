import time
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from tests.test_joint_panel import setup,NOW,SOURCE
from tests import test_panel_tuning
from x2_kinematics.aimdk_bridge.dashboard import telemetry
from x2_kinematics.aimdk_bridge.protocol import ARM_NAMES
from x2_kinematics.aimdk_bridge.cartesian_pose import pose_record


class CartesianPoseTests(unittest.TestCase):
    def test_current_pose_and_preview_exist_before_control_and_match_flange_fk(self):
        e,s,p=setup('observe');p.step(.004,NOW,SOURCE)
        pose=e.snapshot(NOW,SOURCE)['cartesian_pose']
        self.assertTrue(pose['fresh']);self.assertTrue(pose['target_is_preview'])
        self.assertIsNone(e.control)
        for side in ('left','right'):
            expected=e.model.pose(p.q,side) @ np.asarray(e.flange_config['wrist_from_sensor'][side])
            np.testing.assert_allclose(pose['arms'][side]['actual']['torso_from_flange'],expected)
            self.assertEqual(pose['arms'][side]['actual'],pose['arms'][side]['target'])

    def test_missing_pose_does_not_fabricate_zero_position(self):
        e,_,_=setup('web')
        pose=e.snapshot(NOW,SOURCE)['cartesian_pose']
        self.assertFalse(pose['fresh']);self.assertIsNone(pose['arms']['left'])

    def test_geometry_updates_without_waist_or_dynamics_readiness(self):
        e,s,p=setup('web')
        q=p.q.copy();q[1]=-.12  # Outside planning range, but geometric FK remains defined.
        e.arm_feedback(telemetry(ARM_NAMES,q,np.zeros(14),e.model.gravity(q),SOURCE),NOW,SOURCE)
        self.assertIsNone(e.sample)
        pose=e.snapshot(NOW,SOURCE)['cartesian_pose']
        self.assertTrue(pose['fresh'])
        expected=e.model.pose(q,'left') @ e.flange_config['wrist_from_sensor']['left']
        np.testing.assert_allclose(pose['arms']['left']['actual']['torso_from_flange'],expected)

    def test_pose_cache_expires_even_if_http_remains_alive(self):
        e,s,p=setup();p.step(.004,NOW,SOURCE);s.write(e.snapshot(NOW,SOURCE))
        s.updated_ns=time.monotonic_ns()-300_000_000
        self.assertFalse(s.read()['cartesian_pose']['fresh'])
        self.assertTrue(s.snapshot['cartesian_pose']['fresh'])

    def test_rpy_and_quaternion_conventions_reconstruct_the_same_pose(self):
        for angles in ([.2,-.3,2.9],[0,np.pi/2,.5]):
            t=np.eye(4);t[:3,:3]=Rotation.from_euler('xyz',angles).as_matrix();t[:3,3]=[.1,.2,.3]
            pose=pose_record(t)
            np.testing.assert_allclose(Rotation.from_euler('xyz',pose['rpy_rad']).as_matrix(),t[:3,:3],atol=1e-12)
            np.testing.assert_allclose(Rotation.from_quat(pose['quaternion_xyzw']).as_matrix(),t[:3,:3],atol=1e-12)
            np.testing.assert_allclose(pose['xyz_m'],[.1,.2,.3])

    def test_rebase_uses_new_measured_pose_and_preserves_initial_torque(self):
        helper=test_panel_tuning.PanelTuningTests()
        e,s,p,_=helper.cartesian()
        old=e.control.anchors['left'].copy()
        p.q[3]-=.02
        p.step(.004,NOW+4_000_000,SOURCE+4_000_000)
        sent=helper.command(e,s,'cartesian_rebase',now_ns=NOW+4_000_000,source_ns=SOURCE+4_000_000)
        self.assertEqual(e.control.state,'armed');self.assertEqual(e.control.reference_generation,2)
        self.assertGreater(np.max(np.abs(e.control.anchors['left']-old)),1e-5)
        for side in ('left','right'):
            np.testing.assert_allclose(e.control.targets[side],e.control.model.pose(p.q,side))
            np.testing.assert_allclose(e.control.offsets[side],0)
        np.testing.assert_allclose(sent[0].extra-sent[0].kd*p.dq,p.tau,atol=1e-10)


if __name__=='__main__':unittest.main()
