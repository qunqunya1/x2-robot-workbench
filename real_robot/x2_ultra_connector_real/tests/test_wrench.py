import unittest
import numpy as np

from x2_kinematics.wrench import AccelerationFromVelocity, estimate_wrench, impedance_torque, external_joint_residual, window_model_torque


class WrenchContractTests(unittest.TestCase):
    def test_resting_impedance_includes_pd_and_extra(self):
        q = np.zeros(7)
        target = np.arange(1, 8)*.01
        kp = np.arange(1, 8)*10.
        gravity = np.arange(7)*.1
        torque = impedance_torque(q, np.zeros(7), target, kp, np.ones(7), gravity)
        # At static equilibrium the environment balances the spring, not the
        # separately commanded gravity compensation.
        residual = external_joint_residual(gravity, torque)
        np.testing.assert_allclose(residual, -kp*target)

    def test_zero_velocity_target_is_explicit(self):
        zeros, ones = np.zeros(7), np.ones(7)
        np.testing.assert_allclose(impedance_torque(zeros, ones, zeros, ones, ones, zeros), -ones)
        np.testing.assert_allclose(impedance_torque(zeros, ones, zeros, ones, ones, zeros, dq_target=ones), zeros)

    def test_reject_unobservable_and_saturated_results(self):
        j = np.c_[np.eye(6), np.zeros(6)]
        self.assertTrue(estimate_wrench(j, np.zeros(7)).valid)
        j[5] = 0
        self.assertFalse(estimate_wrench(j, np.zeros(7)).valid)
        self.assertIn("rank_deficient", estimate_wrench(j, np.zeros(7)).reasons)
        self.assertFalse(estimate_wrench(np.c_[np.eye(6), np.zeros(6)], np.zeros(7), torque_saturated=True).valid)

    def test_time_discontinuity_is_rejected(self):
        acceleration = AccelerationFromVelocity()
        value, valid = acceleration.update(np.zeros(7), 1.)
        self.assertFalse(valid)
        with self.assertRaises(ValueError):
            acceleration.update(np.zeros(7), .9)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            estimate_wrench(np.zeros((7, 6)), np.zeros(7))
        with self.assertRaises(ValueError):
            estimate_wrench(np.zeros((6, 7)), np.full(7, np.nan))
        with self.assertRaises(ValueError):
            impedance_torque(np.zeros(7), np.zeros(7), np.zeros(7), -np.ones(7), np.ones(7), np.zeros(7))

    def test_window_rejects_stale_or_wrong_shape_data(self):
        z, m = np.zeros(7), np.eye(7)
        for dt in (0., -.01, .2, np.nan):
            with self.assertRaises(ValueError):
                window_model_torque(m, m, z, z, z, z, dt)
        with self.assertRaises(ValueError):
            window_model_torque(np.eye(6), m, z, z, z, z, .005)


if __name__ == "__main__":
    unittest.main()
