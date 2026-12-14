import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from x2_kinematics.aimdk_bridge.dynamics import LiveWaistArmDynamics
from x2_kinematics.aimdk_bridge.wrench_calibration import (
    SCHEMA, WrenchCalibration, fit_profile, friction_torque, matched_sweep,
)
from x2_kinematics.flange_sensor import wrench_in_sensor_frame
from x2_kinematics.wrench import estimate_wrench


def synthetic_row(axis, position, velocity, stamp, *, dry=.18, viscous=1.3):
    q, dq = np.zeros(14), np.zeros(14)
    q[[axis, axis + 7]], dq[[axis, axis + 7]] = position, velocity
    gravity = np.linspace(-2., 3., 14) + np.sin(q)
    # Common pose-dependent model error plus a constant effort offset.
    effort = gravity + .45 + .7 * q + dry * np.sign(dq) + viscous * dq
    return dict(stamp=stamp, q=q, dq=dq, effort=effort, model_gravity=gravity,
                waist=[0., .05, .02], gravity=[0., 0., -9.81])


def campaign():
    sweeps, static = [], []
    for axis in range(7):
        speeds = []
        for requested in (.055, .09, .125):
            passes = []
            for direction in (1, -1):
                velocity = requested * (1 + .035 * direction)
                positions = direction * np.linspace(-.10, .10, 23)
                passes.append([synthetic_row(axis, q, direction * velocity, round(i * .2e9 / (22 * velocity)))
                               for i, q in enumerate(positions)])
            speeds.append(dict(speed=requested, forward=passes[0], reverse=passes[1]))
        sweeps.append(speeds)
        low = [synthetic_row(axis, 0., 0., i) for i in range(5)]
        high = [synthetic_row(axis, 0., 0., i) for i in range(5)]
        for row in low:
            row['effort'][[axis, axis + 7]] += .08
        static.append((low, high))
    return sweeps, static


class WrenchFrictionCalibrationTest(unittest.TestCase):
    def test_recovers_only_friction_with_common_bias_and_gravity_error(self):
        result = fit_profile({}, *campaign())
        self.assertEqual(result['schema'], SCHEMA)
        for side, joints in result['joints'].items():
            self.assertEqual(result['validation'][side]['enabled_joints'], 7)
            self.assertLess(result['validation'][side]['joint_rms_after_Nm'], 1e-10)
            for joint in joints:
                self.assertAlmostEqual(joint['coulomb_Nm'], .18)
                self.assertAlmostEqual(joint['viscous_Nm_s_rad'], 1.3)
                self.assertAlmostEqual(joint['settled_half_difference_Nm'], .04)

    def test_rejects_unmatched_waist_and_disables_joint_on_bad_holdout(self):
        sweeps, static = campaign()
        pair = sweeps[0][1]
        for row in pair['forward']:
            row['effort'][0] -= .6
        for row in sweeps[1][0]['reverse']:
            row['waist'][0] += .05
        invalid = sweeps[1][0]
        self.assertEqual(len(matched_sweep(invalid['forward'], invalid['reverse'], 1, invalid['speed'])), 0)
        left = fit_profile({}, sweeps, static)['joints']['left']
        self.assertEqual(left[0]['reason'], 'holdout_not_improved')
        self.assertEqual(left[1]['reason'], 'insufficient_pairs')
        self.assertTrue(left[2]['enabled'])

    def test_saved_profile_preserves_rest_and_cancels_friction_wrench_with_matching_frame(self):
        model = LiveWaistArmDynamics()
        config = Path(__file__).resolve().parents[1] / 'configs' / 'virtual_flange_sensor.json'
        flange = json.loads(config.read_text(encoding='utf-8'))
        q = [-.4, .7, .2, -1., .1, .1, .1, -.4, -.7, -.2, -1., -.1, .1, -.1]
        with TemporaryDirectory() as folder:
            calibration = WrenchCalibration(model, flange, folder, 'test-robot')
            old_path = calibration.path.with_name(calibration.path.name.removeprefix('friction-'))
            old_path.write_text('{"schema":"x2.quasistatic-wrench.v1"}', encoding='utf-8')
            self.assertIsNone(WrenchCalibration(model, flange, folder, 'test-robot').profile)
            profile = fit_profile(calibration.identity, *campaign())
            calibration.save(profile)
            calibration = WrenchCalibration(model, flange, folder, 'test-robot')
            self.assertEqual(calibration.profile, profile)
            dq = [.09] * 7 + [-.09] * 7
            state = dict(connection='live', wrench=dict(torque_source='measured', available_at_s=123.,
                arms={side: {'valid': True} for side in ('left', 'right')},
                calibration_motion=dict(q_rad=q, dq_rad_s=dq, waist_q_rad=[0., 0., 0.])))
            moving = calibration.readback(state)
            self.assertTrue(moving['friction_active'])
            self.assertEqual(moving['applied_at_s'], 123.)
            for side, velocity in (('left', dq[:7]), ('right', dq[7:])):
                friction = friction_torque(velocity, profile['joints'][side])
                wrist = model.pose(q, side)
                sensor = wrist @ np.asarray(flange['wrist_from_sensor'][side])
                raw = estimate_wrench(model.jacobian(q, side), -friction)
                self.assertTrue(raw.valid)
                np.testing.assert_allclose(wrench_in_sensor_frame(raw.wrench, wrist, sensor) + moving['correction'][side],
                                           np.zeros(6), atol=1e-9)
            state['wrench']['calibration_motion']['dq_rad_s'] = [.01] * 14
            self.assertFalse(calibration.readback(state)['friction_active'])
            self.assertEqual(calibration.readback(state)['correction']['left'], [0.] * 6)
            state['wrench'].pop('calibration_motion')
            self.assertIsNone(calibration.readback(state)['correction'])
