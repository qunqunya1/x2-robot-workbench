import unittest
import numpy as np

from x2_kinematics.cartesian_impedance import DualArmCartesianImpedance
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.__main__ import DEMO_Q


class CartesianImpedanceTests(unittest.TestCase):
    def setUp(self):
        self.model = PinocchioDynamics()
        self.q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
        self.targets = {s: self.model.pose(self.q, s) for s in ("left", "right")}

    def test_equilibrium_is_gravity_once_with_zero_joint_position_spring(self):
        controller = DualArmCartesianImpedance(self.model)
        cmd = controller.compute(self.q, np.zeros(14), self.targets)
        self.assertTrue(cmd.valid)
        np.testing.assert_allclose(cmd.kp, 0)
        np.testing.assert_allclose(cmd.predicted_total_torque_Nm, self.model.gravity(self.q), atol=1e-12)
        self.assertFalse(cmd.as_dict()["external_wrench_feedback_used"])

    def test_local_anisotropic_spring_maps_through_correct_jacobian(self):
        controller = DualArmCartesianImpedance(self.model, stiffness=[200, 400, 600, 3, 4, 5])
        target = {s: t.copy() for s, t in self.targets.items()}
        rotation = target["left"][:3, :3]
        target["left"][:3, 3] += rotation @ [0, .005, 0]
        cmd = controller.compute(self.q, np.zeros(14), target)
        np.testing.assert_allclose(cmd.wrench_desired_axes[0], [0, 2, 0, 0, 0, 0], atol=1e-12)
        expected = self.model.jacobian(self.q, "left").T @ np.r_[rotation @ [0, 2, 0], np.zeros(3)]
        np.testing.assert_allclose(cmd.task_torque_Nm[:7], expected, atol=1e-12)
        np.testing.assert_allclose(cmd.task_torque_Nm[7:], 0, atol=1e-12)

    def test_supplied_gravity_replaces_model_gravity_without_double_add(self):
        cmd = DualArmCartesianImpedance(self.model).compute(self.q, np.zeros(14), self.targets,
                                                           gravity_torque_Nm=np.ones(14)*.4)
        np.testing.assert_allclose(cmd.predicted_total_torque_Nm, .4)

    def test_total_torque_clipping_preserves_firmware_command_equation(self):
        self.model.effort_limits = np.ones(14)*.1
        dq = np.linspace(-.1, .1, 14)
        cmd = DualArmCartesianImpedance(self.model).compute(self.q, dq, self.targets)
        self.assertFalse(cmd.valid)
        self.assertTrue(np.any(cmd.joint_saturated))
        actual = cmd.kp*(cmd.q_target_rad-self.q)-cmd.kd*dq+cmd.torque_extra_Nm
        np.testing.assert_allclose(actual, cmd.predicted_total_torque_Nm, atol=1e-15)
        self.assertLessEqual(np.max(np.abs(actual)), .1+1e-15)

    def test_nullspace_posture_torque_does_not_drive_task_acceleration(self):
        controller = DualArmCartesianImpedance(self.model, q_rest=self.q+.03)
        cmd = controller.compute(self.q, np.zeros(14), self.targets)
        mass, _ = self.model.terms(self.q, np.zeros(14))
        for i, side in enumerate(("left", "right")):
            s = slice(i*7, (i+1)*7)
            acceleration = self.model.jacobian(self.q, side) @ np.linalg.solve(mass[s, s], cmd.nullspace_torque_Nm[s])
            np.testing.assert_allclose(acceleration, 0, atol=1e-10)

    def test_input_and_gain_validation_and_large_target_flag(self):
        with self.assertRaises(ValueError):
            DualArmCartesianImpedance(self.model, stiffness=[-1]*6)
        with self.assertRaises(ValueError):
            DualArmCartesianImpedance(self.model).compute(self.q, np.zeros(14), {"left": self.targets["left"]})
        with self.assertRaises(ValueError):
            DualArmCartesianImpedance(self.model).compute(self.q, np.full(14, np.nan), self.targets)
        self.targets["left"][:3, 3] += [.2, 0, 0]
        cmd = DualArmCartesianImpedance(self.model).compute(self.q, np.zeros(14), self.targets)
        self.assertFalse(cmd.valid)
        self.assertIn("left_target_error_exceeds_configured_bound", cmd.reasons)
        self.assertLessEqual(np.linalg.norm(cmd.wrench_desired_axes[0, :3]), 12.+1e-12)


if __name__ == "__main__":
    unittest.main()
