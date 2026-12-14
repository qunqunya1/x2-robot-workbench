"""Runtime fault paths and real model math; no robot publisher is used."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace as Obj
import unittest

import numpy as np

from x2_kinematics.aimdk_bridge.dynamics import LiveWaistArmDynamics
from x2_kinematics.aimdk_bridge.protocol import (decode_arm, build_command, verify_sdk_types, ARM_NAMES, WAIST_NAMES)
from x2_kinematics.aimdk_bridge.runtime import ArmRuntime
from x2_kinematics.pinocchio_backend import PinocchioDynamics

ROOT = Path(__file__).resolve().parents[1]
SOURCE = 1_800_000_000_000_000_000
MONO = 10_000_000_000
Q = np.array([-.4, .7, .2, -1., .1, .1, .1, -.4, -.7, -.2, -1., -.1, .1, -.1])


class Header:
    def __init__(self):
        self.stamp = Obj(sec=0, nanosec=0)
        self.sequence = 0
        self.frame_id = ""


class Joint:
    def __init__(self):
        self.name = ""
        self.position = self.velocity = self.effort = self.stiffness = self.damping = 0.
        self.error_code = 0


class Array:
    def __init__(self):
        self.header, self.joints, self.state = Header(), [], Obj(value=0)


def message(names, q, dq=None, torque=None, ns=SOURCE):
    m = Array()
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 1_000_000_000)
    for i, name in enumerate(names):
        j = Joint()
        j.name, j.position = name, float(q[i])
        j.velocity = 0. if dq is None else float(dq[i])
        j.effort = 0. if torque is None else float(torque[i])
        m.joints.append(j)
    return m


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((ROOT/"configs/aimdk_1_1_5.json").read_text(encoding="utf-8"))
        self.flange = json.loads((ROOT/"configs/virtual_flange_sensor.json").read_text(encoding="utf-8"))
        self.model = LiveWaistArmDynamics()
        self.waist_q = np.array([.1, -.05, .08])
        self.model.set_waist(self.waist_q)

    def runtime(self, mode="observe"):
        cfg = copy.deepcopy(self.cfg)
        if mode == "gravity":
            for flag in ("actual_onboard_sdk_verified", "base_assumption_confirmed",
                         "control_ownership_confirmed", "effort_feedback_semantics_confirmed"):
                cfg[flag] = True
            cfg["gravity_ramp_s"] = .01
        return ArmRuntime(self.model, cfg, self.flange, mode=mode)

    def feed(self, runtime, dt=0., torque=None, q=Q):
        ns, recv = SOURCE+round(dt*1e9), MONO+round(dt*1e9)
        runtime.update_waist(message(WAIST_NAMES, self.waist_q, ns=ns), recv, ns)
        tau = self.model.gravity(q) if torque is None else torque
        return runtime.update_arm(message(ARM_NAMES, q, torque=tau, ns=ns), recv, ns)

    def test_full_model_matches_reduced_model_at_nonzero_waist(self):
        reduced = PinocchioDynamics(waist_reference_rad=self.waist_q)
        np.testing.assert_allclose(self.model.gravity(Q), reduced.gravity(Q), atol=1e-12)
        m, h = self.model.terms(Q, np.zeros(14))
        mr, hr = reduced.terms(Q, np.zeros(14))
        np.testing.assert_allclose(m, mr, atol=1e-12)
        np.testing.assert_allclose(h, hr, atol=1e-12)
        for side in ("left", "right"):
            np.testing.assert_allclose(self.model.pose(Q, side), reduced.pose(Q, side), atol=1e-12)
            np.testing.assert_allclose(self.model.jacobian(Q, side), reduced.jacobian(Q, side), atol=1e-12)

    def test_named_feedback_is_reordered_and_blank_order_is_reported(self):
        m = message(ARM_NAMES, Q, torque=np.arange(14))
        m.joints.reverse()
        sample = decode_arm(m, MONO)
        np.testing.assert_array_equal(sample.q, Q)
        np.testing.assert_array_equal(sample.torque, np.arange(14))
        for j in m.joints:
            j.name = ""
        sample = decode_arm(m, MONO)
        self.assertEqual(sample.ordering, "documented_index_order_empty_names")
        self.assertEqual(sample.q[0], Q[-1])

    def test_rejected_velocity_frame_records_named_joint_and_raw_values(self):
        runtime=self.runtime()
        self.feed(runtime)
        ns=SOURCE+1_000_000;received=MONO+1_000_000
        dq=np.zeros(14);dq[10]=-1.25
        msg=message(ARM_NAMES,Q,dq=dq,ns=ns);msg.joints.reverse()
        runtime.update_waist(message(WAIST_NAMES,self.waist_q,ns=ns),received,ns)
        with self.assertRaisesRegex(ValueError,'arm_velocity_exceeded'):
            runtime.update_arm(msg,received,ns)
        evidence=runtime.last_velocity_violation
        self.assertEqual(evidence['joint_name'],ARM_NAMES[10])
        self.assertEqual(evidence['reported_velocity_rad_s'],-1.25)
        self.assertEqual(evidence['source_ns'],ns)
        self.assertEqual(evidence['received_ns'],received)
        self.assertEqual(evidence['limit_rad_s'],self.cfg['max_joint_velocity_rad_s'])
        np.testing.assert_array_equal(evidence['reported_dq_rad_s'],dq)
        self.feed(runtime,dt=.002)
        self.assertEqual(runtime.velocity_violation_count,1)
        self.assertEqual(runtime.last_velocity_violation,evidence)

    def test_partial_names_motor_error_and_nan_are_rejected(self):
        for kind in ("names", "error", "nan", "group"):
            m = message(ARM_NAMES, Q)
            if kind == "names": m.joints[0].name = ""
            if kind == "error": m.joints[4].error_code = 7
            if kind == "nan": m.joints[1].velocity = float("nan")
            if kind == "group": m.state.value = 4
            with self.assertRaises(ValueError): decode_arm(m, MONO)

    def test_observer_has_no_command_plan_and_matches_zero_external_load(self):
        r = self.runtime()
        result = None
        for k in range(8):
            _, result = self.feed(r, k*.002)
        self.assertGreater(r.output_count, 0)
        self.assertIsNone(r.command(MONO+14_000_000, SOURCE+14_000_000))
        self.assertIsNone(r.exit_hold())
        np.testing.assert_allclose(r.estimator.estimator.filters[0].value, 0, atol=1e-11)
        self.assertFalse(r.quality()["physical_assumptions_confirmed"])

    def test_gravity_mode_requires_explicit_configuration(self):
        with self.assertRaises(ValueError):
            ArmRuntime(self.model, self.cfg, self.flange, mode="gravity")

    def test_initial_total_torque_is_preserved_and_ramp_starts_at_command(self):
        r = self.runtime("gravity")
        g = self.model.gravity(Q)
        self.feed(r, torque=g*.5)
        first = r.command(MONO, SOURCE)
        np.testing.assert_allclose(first.extra, g*.5)
        self.feed(r, .006, torque=g*.5)
        second = r.command(MONO+6_000_000, SOURCE+6_000_000)
        np.testing.assert_allclose(second.extra, .8*g)
        self.feed(r, .010, torque=g)
        final = r.command(MONO+10_000_000, SOURCE+10_000_000)
        np.testing.assert_allclose(final.extra, g)

    def test_feedback_timeout_latches_gravity_fault_and_hold_uses_last_pose(self):
        r = self.runtime("gravity")
        self.feed(r)
        r.command(MONO, SOURCE)
        with self.assertRaisesRegex(ValueError, "watchdog"):
            r.command(MONO+100_000_000, SOURCE+100_000_000)
        self.assertIsNotNone(r.fault)
        plan = r.exit_hold()
        np.testing.assert_array_equal(plan.target, Q)
        self.assertGreater(np.min(plan.kp), 0)
        with self.assertRaisesRegex(ValueError, "latched_fault"):
            self.feed(r, .102)

    def test_stale_clock_duplicate_and_feedback_gap_do_not_reuse_old_estimate(self):
        r = self.runtime()
        self.feed(r)
        with self.assertRaises(ValueError):
            self.feed(r)
        self.assertIsNone(r.estimator.estimator.previous_packet)
        self.feed(r, .002)
        with self.assertRaises(ValueError):
            self.feed(r, .03)
        m = message(ARM_NAMES, Q)
        with self.assertRaisesRegex(ValueError, "clock_mismatch"):
            r.update_arm(m, MONO, SOURCE+1_000_000_000)

    def test_waist_motion_invalidates_observer_without_sending_commands(self):
        r = self.runtime()
        m = message(WAIST_NAMES, self.waist_q, dq=np.ones(3)*.2)
        with self.assertRaisesRegex(ValueError, "waist_moving"):
            r.update_waist(m, MONO, SOURCE)
        self.assertIsNone(r.command(MONO, SOURCE))

    def test_limit_mismatch_preview_is_flagged_but_gravity_output_refuses(self):
        q = Q.copy(); q[1] = self.model.lower[1]-.02
        r = self.runtime()
        self.feed(r, q=q)
        self.assertIn("outside_urdf_planning_limits", r.quality()["warnings"])
        active = self.runtime("gravity")
        with self.assertRaisesRegex(ValueError, "arm_outside"):
            self.feed(active, q=q)
        self.assertIsNotNone(active.fault)

    def test_flange_calibration_required_and_passive_limits_are_only_a_warning(self):
        cfg = dict(self.cfg, actual_onboard_sdk_verified=True,
                   base_assumption_confirmed=True, effort_feedback_semantics_confirmed=True)
        r = ArmRuntime(self.model, cfg, self.flange)
        self.assertIn("virtual_flange_calibration_unconfirmed", r.quality()["reasons"])
        calibrated = dict(self.flange, calibration_confirmed=True)
        r = ArmRuntime(self.model, cfg, calibrated)
        q = Q.copy(); q[1] = self.model.lower[1]-.02
        self.feed(r, q=q)
        self.assertTrue(r.quality()["physical_assumptions_confirmed"])
        self.assertEqual(r.quality()["warnings"], ["outside_urdf_planning_limits"])

    def test_singular_diagnostics_remain_serializable(self):
        from x2_kinematics.aimdk_bridge.node import diagnostic_json
        result = json.loads(diagnostic_json({"condition": float("inf"),
                                            "arms": [float("nan"), 3.], "valid": False}))
        self.assertEqual(result, {"condition": None, "arms": [None, 3.], "valid": False})

    def test_proposal_encodes_all_sdk_fields_and_uses_nm(self):
        q, p, d, tau = Q, np.ones(14)*2, np.ones(14)*.5, np.arange(14)*.1
        m = build_command(Array, Joint, q_target=q, kp=p, kd=d, extra=tau,
                          source_ns=SOURCE, sequence=12)
        self.assertEqual(len(m.joints), 14)
        self.assertEqual(m.header.sequence, 12)
        for i, joint in enumerate(m.joints):
            self.assertEqual((joint.name, joint.position, joint.velocity, joint.effort, joint.stiffness, joint.damping),
                             (ARM_NAMES[i], q[i], 0., tau[i], p[i], d[i]))
        self.assertEqual(len(verify_sdk_types(Array, Joint, Array, Joint)), 2)


if __name__ == "__main__":
    unittest.main()
