"""Streaming contracts: causal windows, missing telemetry and per-arm faults."""
import unittest
import numpy as np

from x2_kinematics.dual_wrench import DualArmWrenchEstimator, JointFeedback, feedback_from_impedance


class UnitMassModel:
    def terms(self, q, dq):
        return np.eye(14), np.zeros(14)

    def jacobian(self, q, side):
        return np.c_[np.eye(6), np.zeros(6)]


def packet(t, velocity=None, torque=None, source="measured", saturated=(False, False)):
    return JointFeedback(t, np.zeros(14), np.zeros(14) if velocity is None else velocity,
                         np.zeros(14) if torque is None else torque, source, saturated)


class StreamingWrenchTests(unittest.TestCase):
    def test_high_rate_torque_impulses_are_integrated_causally(self):
        estimator = DualArmWrenchEstimator(UnitMassModel())
        velocity = np.zeros(14)
        # Unit inertia, no external force: measured motor torque alone accounts
        # for velocity changes. The current/future torque jump must not leak
        # into the already elapsed window.
        torques = [4., -2., 6., -4., 1., 100.]
        result = None
        for k, torque in enumerate(torques):
            if k:
                velocity += torques[k-1]*.001
            result = estimator.update(packet(k*.001, velocity.copy(), np.full(14, torque)))
            if k < 5:
                self.assertIsNone(result)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result.wrench, 0, atol=1e-12)
        self.assertEqual(result.window_samples, 5)
        self.assertAlmostEqual(result.window_end_s-result.window_start_s, .005)

    def test_gap_clears_state_and_requires_new_warmup(self):
        estimator = DualArmWrenchEstimator(UnitMassModel())
        estimator.update(packet(0.))
        estimator.update(packet(.001))
        with self.assertRaises(ValueError):
            estimator.update(packet(.020))
        self.assertIsNone(estimator.previous_packet)
        self.assertIsNone(estimator.update(packet(.021)))

    def test_nonmonotonic_or_invalid_input_clears_state(self):
        estimator = DualArmWrenchEstimator(UnitMassModel())
        estimator.update(packet(.01))
        with self.assertRaises(ValueError):
            estimator.update(packet(.009))
        estimator.update(packet(.02))
        bad = JointFeedback(.021, np.full(14, np.nan), np.zeros(14), np.zeros(14))
        with self.assertRaises(ValueError):
            estimator.update(bad)
        self.assertIsNone(estimator.previous_packet)

    def test_changing_torque_source_requires_reinitialisation(self):
        estimator = DualArmWrenchEstimator(UnitMassModel())
        estimator.update(packet(0.))
        with self.assertRaises(ValueError):
            estimator.update(packet(.001, source="reconstructed"))

    def test_one_arm_saturation_does_not_mark_other_arm_invalid(self):
        estimator = DualArmWrenchEstimator(UnitMassModel())
        for k in range(6):
            result = estimator.update(packet(k*.001, saturated=(k == 2, False)))
        self.assertFalse(result.valid[0])
        self.assertTrue(result.valid[1])
        self.assertIn("actuator_saturation", result.reasons[0])

    def test_jitter_uses_actual_window_duration(self):
        estimator = DualArmWrenchEstimator(UnitMassModel(), window_s=.005)
        result = None
        for t in (0., .0012, .0021, .0033, .0042, .0056):
            result = estimator.update(packet(t, velocity=np.ones(14)*2*t, torque=np.ones(14)*2))
        self.assertAlmostEqual(result.window_end_s-result.window_start_s, .0056)
        np.testing.assert_allclose(result.wrench, 0, atol=1e-12)

    def test_impedance_fallback_is_labelled_reconstructed(self):
        z, one = np.zeros(14), np.ones(14)
        feedback = feedback_from_impedance(0., z, z, one*.01, one*20, one, one*.1)
        self.assertEqual(feedback.torque_source, "reconstructed")
        np.testing.assert_allclose(feedback.actuator_torque_Nm, .3)


if __name__ == "__main__":
    unittest.main()
