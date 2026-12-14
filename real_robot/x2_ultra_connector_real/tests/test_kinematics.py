"""Numerical model checks, not hardware or collision-safety acceptance."""
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from x2_kinematics import ArmKinematics, IKOptions, cartesian_target, pose_matrix, solve_dual_arm
from x2_kinematics.core import pose_error

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models" / "x2_ultra.urdf"
METRICS = {}


def tool_offset():
    # Synthetic offset tests lever arm/orientation handling; not OmniPicker CAD.
    t = np.eye(4)
    t[:3, 3] = [.012, -.008, .08]
    t[:3, :3] = Rotation.from_euler("xyz", [.2, -.1, .15]).as_matrix()
    return t


class KinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arms = {side: ArmKinematics(MODEL, side) for side in ("left", "right")}
        cls.seeds = {"left": np.array([-.4, .7, .2, -1., .1, .1, .1]),
                     "right": np.array([-.4, -.7, -.2, -1., -.1, .1, -.1])}

    def test_independent_mujoco_fk_and_jacobian(self):
        root = ET.parse(MODEL).getroot()
        for link in root.findall("link"):
            for tag in ("visual", "collision"):
                for element in link.findall(tag):
                    link.remove(element)
        compiler = root.find("mujoco/compiler")
        compiler.set("fusestatic", "false")
        compiler.set("balanceinertia", "true")
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        data = mujoco.MjData(model)
        rng = np.random.default_rng(20261029)
        max_position = max_rotation = max_jacobian = 0.
        count = 0
        for side in ("left", "right"):
            for tcp in (None, tool_offset()):
                arm = ArmKinematics(MODEL, side, tcp)
                torso_id = model.body("torso_link").id
                tip_id = model.body(arm.tip_link).id
                ids = [model.joint(name).id for name in arm.joint_names]
                dofs = [model.jnt_dofadr[j] for j in ids]
                for _ in range(12):
                    q = arm.lower+rng.uniform(.2, .8, 7)*(arm.upper-arm.lower)
                    data.qpos[:] = 0
                    # Nonzero waist verifies the solver really uses torso frame.
                    for name, angle in zip(("waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"), [.24, -.13, .12]):
                        data.qpos[model.joint(name).qposadr[0]] = angle
                    for joint_id, value in zip(ids, q):
                        data.qpos[model.jnt_qposadr[joint_id]] = value
                    mujoco.mj_forward(model, data)
                    torso = np.eye(4)
                    torso[:3, :3] = data.xmat[torso_id].reshape(3, 3)
                    torso[:3, 3] = data.xpos[torso_id]
                    tip = np.eye(4)
                    tip[:3, :3] = data.xmat[tip_id].reshape(3, 3)
                    tip[:3, 3] = data.xpos[tip_id]
                    point = tip @ arm.tip_from_tcp
                    reference = np.linalg.inv(torso) @ point
                    actual = arm.fk(q)
                    error = pose_error(reference, actual)
                    max_position = max(max_position, np.linalg.norm(error[:3]))
                    max_rotation = max(max_rotation, np.linalg.norm(error[3:]))
                    linear = np.zeros((3, model.nv))
                    angular = np.zeros((3, model.nv))
                    mujoco.mj_jac(model, data, linear, angular, point[:3, 3], tip_id)
                    reference_jac = np.vstack((torso[:3, :3].T @ linear[:, dofs], torso[:3, :3].T @ angular[:, dofs]))
                    max_jacobian = max(max_jacobian, np.max(np.abs(reference_jac-arm.jacobian(q))))
                    count += 1
        METRICS["mujoco_reference"] = dict(cases=count, max_position_error_m=float(max_position),
                                          max_rotation_error_rad=float(max_rotation),
                                          max_jacobian_element_error=float(max_jacobian))
        self.assertLess(max_position, 1e-10)
        self.assertLess(max_rotation, 1e-10)
        self.assertLess(max_jacobian, 1e-10)

    def test_jacobian_central_finite_difference(self):
        rng = np.random.default_rng(20261030)
        maximum = 0.
        for side in ("left", "right"):
            arm = ArmKinematics(MODEL, side, tool_offset())
            for _ in range(10):
                q = arm.lower+rng.uniform(.2, .8, 7)*(arm.upper-arm.lower)
                numerical = np.zeros((6, 7))
                for k in range(7):
                    delta = np.eye(7)[k]*1e-6
                    plus, minus = arm.fk(q+delta), arm.fk(q-delta)
                    numerical[:3, k] = (plus[:3, 3]-minus[:3, 3])/2e-6
                    numerical[3:, k] = Rotation.from_matrix(plus[:3, :3] @ minus[:3, :3].T).as_rotvec()/2e-6
                maximum = max(maximum, np.max(np.abs(numerical-arm.jacobian(q))))
        METRICS["finite_difference"] = dict(cases=20, max_jacobian_element_error=float(maximum))
        self.assertLess(maximum, 2e-8)

    def test_local_ik_reachable_targets(self):
        rng = np.random.default_rng(20261031)
        count = 0
        max_position = max_rotation = 0.
        for side in ("left", "right"):
            arm = ArmKinematics(MODEL, side, tool_offset())
            for _ in range(24):
                seed = arm.lower+rng.uniform(.2, .8, 7)*(arm.upper-arm.lower)
                known = seed+rng.uniform(-.04, .04, 7)
                target = arm.fk(known)
                result = arm.ik(target, seed)
                self.assertTrue(result.success, (side, result.as_dict()))
                self.assertTrue(np.all(result.q_rad >= arm.lower))
                self.assertTrue(np.all(result.q_rad <= arm.upper))
                self.assertLessEqual(result.max_seed_change_rad, .4+1e-12)
                error = pose_error(target, arm.fk(result.q_rad))
                max_position = max(max_position, np.linalg.norm(error[:3]))
                max_rotation = max(max_rotation, np.linalg.norm(error[3:]))
                count += 1
        METRICS["local_ik"] = dict(successes=count, cases=48, max_position_error_m=float(max_position),
                                   max_rotation_error_rad=float(max_rotation),
                                   protocol="24 seeded local targets per arm, generated from nearby valid joint configurations; not global reachability")

    def test_continuous_small_cartesian_steps(self):
        max_change = 0.
        count = 0
        for side, arm in self.arms.items():
            q = self.seeds[side].copy()
            for k in range(30):
                target = cartesian_target(arm.fk(q), [.0003, .0001*np.cos(k), .0001], [0, .001, 0], frame="base")
                result = arm.ik(target, q)
                self.assertTrue(result.success, result.as_dict())
                max_change = max(max_change, np.max(np.abs(result.q_rad-q)))
                q = result.q_rad
                count += 1
        METRICS["continuous_steps"] = dict(successes=count, cases=60, max_joint_change_per_target_rad=float(max_change),
                                           note="Kinematic targets only; no timed trajectory, collision, dynamics or hardware")

    def test_unreachable_target_returns_failure_and_bounded_candidate(self):
        arm = self.arms["left"]
        seed = self.seeds["left"].copy()
        before = seed.copy()
        target = cartesian_target(arm.fk(seed), [5, 2, -3])
        result = arm.ik(target, seed, IKOptions(max_iterations=30))
        self.assertFalse(result.success)
        self.assertLessEqual(result.max_seed_change_rad, .4+1e-12)
        np.testing.assert_array_equal(seed, before)
        self.assertTrue(np.all(result.q_rad >= arm.lower))
        self.assertTrue(np.all(result.q_rad <= arm.upper))

    def test_dual_arm_rejects_pair_when_one_arm_fails(self):
        targets = {side: arm.fk(self.seeds[side]) for side, arm in self.arms.items()}
        targets["right"][:3, 3] += [5, 0, 0]
        result = solve_dual_arm(self.arms, targets, self.seeds, IKOptions(max_iterations=20))
        self.assertFalse(result["success"])
        self.assertIsNone(result["accepted_q_rad"])
        self.assertTrue(result["results"]["left"].success)

    def test_invalid_joint_inputs_and_margin(self):
        arm = self.arms["left"]
        for q in ([0]*6, [float("nan")]*7, arm.upper+.01):
            with self.assertRaises(ValueError):
                arm.fk(q)
        q = self.seeds["left"].copy()
        q[3] = arm.upper[3]
        with self.assertRaises(ValueError):
            arm.ik(arm.fk(q), q, IKOptions(joint_margin_rad=.01))

    def test_invalid_pose_and_options(self):
        arm = self.arms["left"]
        q = self.seeds["left"]
        for bad in (np.diag([-1., 1., 1., 1.]), np.zeros((3, 3)), np.full((4, 4), np.nan)):
            with self.assertRaises(ValueError):
                arm.ik(bad, q)
        for opts in (IKOptions(damping=0), IKOptions(orientation_length_m=np.nan), IKOptions(max_iterations=0)):
            with self.assertRaises(ValueError):
                arm.ik(arm.fk(q), q, opts)
        with self.assertRaises(ValueError):
            pose_matrix([0, 0, 0], [0, 0, 0, 0])

    def test_increment_coordinate_conventions(self):
        t = pose_matrix([.1, .2, .3], [np.sqrt(.5), 0, 0, np.sqrt(.5)])
        base = cartesian_target(t, [.01, 0, 0], [.1, 0, 0], "base")
        tcp = cartesian_target(t, [.01, 0, 0], [.1, 0, 0], "tcp")
        np.testing.assert_allclose(base[:3, 3], [.11, .2, .3], atol=1e-12)
        np.testing.assert_allclose(tcp[:3, 3], [.1, .21, .3], atol=1e-12)
        self.assertGreater(np.linalg.norm(base[:3, :3]-tcp[:3, :3]), .1)

    def test_orientation_error_at_half_turn(self):
        target = np.eye(4)
        target[:3, :3] = Rotation.from_rotvec([np.pi, 0, 0]).as_matrix()
        error = pose_error(target, np.eye(4))
        self.assertAlmostEqual(np.linalg.norm(error[3:]), np.pi)


if __name__ == "__main__":
    unittest.main()
