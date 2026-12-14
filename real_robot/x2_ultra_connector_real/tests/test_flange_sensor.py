import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from x2_kinematics.dual_wrench import JointFeedback
from x2_kinematics.flange_sensor import VirtualFlangeSensorEstimator, wrench_in_sensor_frame
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.__main__ import DEMO_Q


def pose(position=(0, 0, 0), angles=(0, 0, 0)):
    t = np.eye(4)
    t[:3, 3] = position
    t[:3, :3] = Rotation.from_euler("xyz", angles).as_matrix()
    return t


class RotatingUnitMass:
    def __init__(self):
        self.tip_from_tcp = {s: np.eye(4) for s in ("left", "right")}

    def terms(self, q, dq):
        return np.eye(14), np.zeros(14)

    def jacobian(self, q, side):
        return np.c_[np.eye(6), np.zeros(6)]

    def pose(self, q, side):
        return pose(angles=(0, 0, q[0 if side == "left" else 7]))


class SensorFrameTests(unittest.TestCase):
    def test_rotation_90_degrees_and_moment_axes(self):
        result = wrench_in_sensor_frame([2, 0, 0, 0, 3, 0], np.eye(4), pose(angles=(0, 0, np.pi/2)))
        np.testing.assert_allclose(result, [0, -2, 0, 3, 0, 0], atol=1e-12)

    def test_sensor_origin_offset_has_correct_cross_product_sign(self):
        result = wrench_in_sensor_frame([2, 0, 0, 0, 0, 0], np.eye(4), pose((0, 0, .1)))
        np.testing.assert_allclose(result, [2, 0, 0, 0, -.2, 0], atol=1e-12)

    def test_transformed_wrench_preserves_virtual_power(self):
        rng = np.random.default_rng(20261029)
        for _ in range(50):
            p = pose(rng.normal(size=3), rng.normal(size=3))
            s = pose(rng.normal(size=3), rng.normal(size=3))
            w, twist = rng.normal(size=6), rng.normal(size=6)
            transformed = wrench_in_sensor_frame(w, p, s)
            v_sensor = twist[:3]+np.cross(twist[3:], s[:3, 3]-p[:3, 3])
            local_twist = np.r_[s[:3, :3].T @ v_sensor, s[:3, :3].T @ twist[3:]]
            self.assertAlmostEqual(float(w @ twist), float(transformed @ local_twist), places=11)

    def test_reject_bad_mounts_and_invalid_wrenches(self):
        with self.assertRaises(ValueError):
            VirtualFlangeSensorEstimator(RotatingUnitMass(), wrist_from_sensor={"left": np.eye(4)})
        mounts = {"left": np.eye(4), "right": np.diag([-1, 1, 1, 1])}
        with self.assertRaises(ValueError):
            VirtualFlangeSensorEstimator(RotatingUnitMass(), wrist_from_sensor=mounts)
        with self.assertRaises(ValueError):
            wrench_in_sensor_frame(np.full(6, np.nan), np.eye(4), np.eye(4))
        with self.assertRaises(ValueError):
            VirtualFlangeSensorEstimator(RotatingUnitMass(), wrist_from_sensor={s: np.eye(4) for s in ("left", "right")},
                                        sensor_convention="unknown")

    def _stream(self, convention):
        # Constant torso force, rapidly rotating declared frame: verify that
        # filtering happens before conversion rather than blending past axes.
        mounts = {"left": np.eye(4), "right": pose(angles=(0, 0, np.pi/2))}
        estimator = VirtualFlangeSensorEstimator(RotatingUnitMass(), wrist_from_sensor=mounts,
                                                 sensor_convention=convention)
        torque = np.zeros(14); torque[0] = -2; torque[7] = -1
        outputs = []
        for k in range(16):
            q = np.zeros(14); q[0] = k*.1
            out = estimator.update(JointFeedback(k*.001, q, np.zeros(14), torque))
            if out is not None:
                outputs.append(out)
                sign = -1 if convention == "support_delta" else 1
                np.testing.assert_allclose(out.wrench[0, :3],
                                           sign*np.array([2*np.cos(q[0]), -2*np.sin(q[0]), 0]), atol=3e-8)
                np.testing.assert_allclose(out.wrench[1, :3], [0, -sign, 0], atol=3e-8)
        return outputs

    def test_each_arm_uses_current_moving_axes_after_filtering(self):
        results = self._stream("environment_on_robot")
        self.assertEqual(len(results), 3)
        self.assertEqual(results[-1].as_dict()["frame_metadata"]["calibration_confirmed"], False)
        self.assertEqual(results[-1].frame, "sensor-local axes, configured flange sensor origin")

    def test_support_sign_is_explicit_and_preserves_validity(self):
        normal, support = self._stream("environment_on_robot"), self._stream("support_delta")
        for a, b in zip(normal, support):
            np.testing.assert_allclose(a.wrench, -b.wrench)
            np.testing.assert_allclose(a.raw_wrench, -b.raw_wrench)
            np.testing.assert_array_equal(a.valid, b.valid)
            self.assertEqual(b.as_dict()["frame_metadata"]["sensor_convention"], "support_delta")

    def test_configured_tcp_offset_is_removed_exactly_once(self):
        tcp = pose((.01, -.02, .09), (.2, -.1, .3))
        mounts = {"left": pose((.02, .01, .04), (.1, .2, -.3)),
                  "right": pose((-.01, -.01, .03), (-.2, .3, .4))}
        dynamics = PinocchioDynamics(tip_from_tcp={s: tcp for s in mounts})
        adapter = VirtualFlangeSensorEstimator(dynamics, wrist_from_sensor=mounts)
        wrist_model = PinocchioDynamics()
        q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
        for side in mounts:
            actual = dynamics.pose(q, side) @ adapter.point_from_sensor[side]
            expected = wrist_model.pose(q, side) @ mounts[side]
            np.testing.assert_allclose(actual, expected, atol=1e-12)

    def test_sensor_offset_and_axes_agree_with_joint_virtual_work(self):
        q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
        dynamics = PinocchioDynamics()
        for side in ("left", "right"):
            wrist = dynamics.pose(q, side)
            sensor = wrist @ pose((.03, -.01, .05), (.3, -.4, .2))
            j = dynamics.jacobian(q, side)
            w = np.array([1.2, -.5, .8, .04, -.03, .02])
            dq = np.arange(1, 8)*.01
            twist = j @ dq
            r = sensor[:3, 3]-wrist[:3, 3]
            sensor_twist = np.r_[sensor[:3, :3].T @ (twist[:3]+np.cross(twist[3:], r)),
                                  sensor[:3, :3].T @ twist[3:]]
            local_wrench = wrench_in_sensor_frame(w, wrist, sensor)
            self.assertAlmostEqual(float((j.T @ w) @ dq), float(local_wrench @ sensor_twist), places=12)

    def test_mujoco_raw_support_sensor_tared_delta_has_opposite_sign(self):
        import mujoco
        # Physical force/torque sensors with a rotated frame, nonzero tool
        # weight and offset centre of mass. This independently checks the sign
        # used by the existing training get_ft_wrench()/negative-bias path.
        model = mujoco.MjModel.from_xml_string("""
          <mujoco><compiler fusestatic="false"/>
          <worldbody><body name="mount"><body name="tool" euler="20 -15 35">
            <inertial mass="0.4" pos="0.01 0 0.02" diaginertia="0.001 0.001 0.001"/>
            <site name="ft" pos="0 0 0"/>
          </body></body></worldbody>
          <sensor><force name="force" site="ft"/><torque name="torque" site="ft"/></sensor>
          </mujoco>""")
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        baseline = data.sensordata.copy()
        self.assertGreater(np.linalg.norm(baseline[:3]), 1.)
        rotation = data.site("ft").xmat.reshape(3, 3).copy()
        body = model.body("tool").id
        for component in range(6):
            for sign in (-1, 1):
                applied = np.zeros(6)
                applied[component] = sign*(1. if component < 3 else .04)
                force = rotation @ applied[:3]
                moment_com = rotation @ applied[3:]+np.cross(data.site("ft").xpos-data.xipos[body], force)
                data.xfrc_applied[body] = np.r_[force, moment_com]
                mujoco.mj_forward(model, data)
                np.testing.assert_allclose(data.sensordata-baseline, -applied, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
