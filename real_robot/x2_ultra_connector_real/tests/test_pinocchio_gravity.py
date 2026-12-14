import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.gravity_compensation import GravityCompensator
from x2_kinematics.__main__ import DEMO_Q


class GravityCommandTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.backend = PinocchioDynamics()
        cls.compensator = GravityCompensator(cls.backend)
        cls.q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]

    def test_scale_and_invalid_input(self):
        np.testing.assert_array_equal(self.compensator.compute(self.q, scale=0), np.zeros(14))
        np.testing.assert_allclose(self.compensator.compute(self.q, scale=.5), .5*self.backend.gravity(self.q))
        for bad in (-.1, 1.1, np.nan):
            with self.assertRaises(ValueError):
                self.compensator.compute(self.q, bad)
        with self.assertRaises(ValueError):
            self.compensator.compute([0]*7)

    def test_total_torque_limit_includes_pd(self):
        command = self.compensator.command(self.q, np.zeros(14), self.q+.001, np.ones(14)*1e8, np.ones(14))
        self.assertTrue(command.predicted_torque_saturated)
        np.testing.assert_allclose(command.torque_extra_Nm, self.backend.gravity(self.q))
        self.assertFalse(command.as_dict()["execution_enabled"])

    def test_out_of_limit_target_is_flagged(self):
        command = self.compensator.command(self.q, np.zeros(14), self.backend.upper+.1, np.ones(14), np.ones(14))
        self.assertFalse(command.within_urdf_limits)

    def test_waist_tilt_changes_gravity_not_torso_relative_arm_fk(self):
        tilted = PinocchioDynamics(waist_reference_rad=(.2, -.12, .15))
        self.assertGreater(np.linalg.norm(tilted.gravity(self.q)-self.backend.gravity(self.q)), .1)
        for side in ("left", "right"):
            np.testing.assert_allclose(tilted.pose(self.q, side), self.backend.pose(self.q, side), atol=1e-12)

    def test_tcp_jacobian_matches_pose_finite_difference(self):
        tool = np.eye(4); tool[:3, 3] = [.01, -.02, .08]
        backend = PinocchioDynamics(tip_from_tcp={"left": tool, "right": tool})
        for arm_index, side in enumerate(("left", "right")):
            numeric = np.zeros((6, 7))
            for k in range(7):
                delta = np.eye(14)[arm_index*7+k]*1e-6
                plus, minus = backend.pose(self.q+delta, side), backend.pose(self.q-delta, side)
                numeric[:3, k] = (plus[:3, 3]-minus[:3, 3])/2e-6
                numeric[3:, k] = Rotation.from_matrix(plus[:3, :3] @ minus[:3, :3].T).as_rotvec()/2e-6
            np.testing.assert_allclose(numeric, backend.jacobian(self.q, side), atol=1e-8, rtol=0)


if __name__ == "__main__":
    unittest.main()
