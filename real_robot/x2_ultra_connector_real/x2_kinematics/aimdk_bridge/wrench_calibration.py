"""Identify joint friction from reciprocal sweeps for diagnostic wrench only."""

from hashlib import sha256
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Lock
from uuid import uuid4

import numpy as np

from ..flange_sensor import SIDES, wrench_in_sensor_frame
from ..wrench import estimate_wrench
from .protocol import ARM_NAMES


SCHEMA = 'x2.wrench-friction.v1'
FRICTION_CALIBRATION = 'reciprocal_friction_v1'
ZERO_SPEED_RAD_S = .02


def calibration_feedback(state):
    return {key: state.get(key) for key in (
        'instance_id', 'control_owner', 'control_state', 'fault', 'emergency_stop', 'connection',
        'q_rad', 'goal_rad', 'trajectory_rad', 'joint_capture_sample', 'gravity_Nm', 'waist_feedback', 'base_imu')}


def vector(value, width):
    result = np.asarray(value, dtype=float)
    if result.shape != (width,) or not np.isfinite(result).all():
        raise ValueError(f'Expected {width} finite values')
    return result


def matched_sweep(forward, reverse, joint, speed):
    """Interpolate opposite constant-speed passes at the same measured angle."""
    arm = slice((joint // 7) * 7, (joint // 7 + 1) * 7)
    tracks = []
    for direction, rows in ((1, forward), (-1, reverse)):
        if len(rows) < 5:
            return np.empty((0, 2))
        q = np.asarray([row['q'] for row in rows])
        dq = np.asarray([row['dq'] for row in rows])
        stamp = np.asarray([row['stamp'] - rows[0]['stamp'] for row in rows]) * 1e-9
        step = (stamp[2:] - stamp[:-2])
        velocity = direction * dq[1:-1, joint]
        speed_change = np.abs(dq[2:, joint] - dq[:-2, joint])
        quiet = np.max(np.abs(np.delete(dq[1:-1, arm], joint % 7, axis=1)), axis=1) < .04
        use = np.flatnonzero((velocity >= max(ZERO_SPEED_RAD_S, .55 * speed)) & (velocity <= 1.45 * speed) &
                             (step > 0) & (step <= .35) & (speed_change <= .45 * step) & quiet) + 1
        if len(use) < 4:
            return np.empty((0, 2))
        residual = [rows[i]['effort'][joint] - rows[i]['model_gravity'][joint] for i in use]
        context = [np.r_[q[i, arm], rows[i]['waist'], rows[i]['gravity']] for i in use]
        angle, indices = np.unique(q[use, joint], return_index=True)
        if len(angle) < 4:
            return np.empty((0, 2))
        data = np.column_stack((stamp[use], dq[use, joint], residual, context))[indices]
        tracks.append((angle, data))
    low = max(angle[0] for angle, _ in tracks)
    high = min(angle[-1] for angle, _ in tracks)
    if high - low < .035:
        return np.empty((0, 2))
    grid = np.linspace(low, high, 9)
    interpolated, close = [], np.ones(len(grid), dtype=bool)
    for angle, data in tracks:
        indices = np.clip(np.searchsorted(angle, grid), 1, len(angle) - 1)
        close &= np.abs(data[indices, 0] - data[indices - 1, 0]) <= .35
        interpolated.append(np.stack([np.interp(grid, angle, col) for col in data[:, 1:].T], axis=1))
    forward, reverse = interpolated
    close &= np.abs(forward[:, 0] + reverse[:, 0]) <= .25 * speed
    delta = (forward - reverse)[close]
    # Columns are velocity, effort residual, seven arm angles, three waist angles and gravity.
    match = ((np.max(np.abs(delta[:, 2:9]), axis=1) < .025) &
             (np.max(np.abs(delta[:, 9:12]), axis=1) < .012) &
             (np.linalg.norm(delta[:, 12:15], axis=1) < .12))
    return delta[match, :2] / 2


def fit_nonnegative(speed, measured):
    design = np.column_stack((np.ones_like(speed), speed))
    unconstrained = np.linalg.lstsq(design, measured, rcond=None)[0]
    if np.all(unconstrained >= 0):
        return unconstrained
    # With two coefficients the best boundary is one of the single-term fits.
    candidates = np.array([[max(0., measured.mean()), 0.],
                           [0., max(0., np.dot(speed, measured) / np.dot(speed, speed))]])
    return min(candidates, key=lambda terms: np.sum((measured - design @ terms) ** 2))


def static_half_difference(passes, joint):
    arm = slice((joint // 7) * 7, (joint // 7 + 1) * 7)
    if min(map(len, passes)) < 4:
        return None
    positive, negative = (np.median([np.r_[row['q'][arm], row['waist'], row['gravity'],
        row['effort'][joint] - row['model_gravity'][joint]] for row in rows], axis=0) for rows in passes)
    delta = positive - negative
    if np.max(np.abs(delta[:7])) > .012 or np.max(np.abs(delta[7:10])) > .012 or np.linalg.norm(delta[10:13]) > .12:
        return None
    return float(delta[13] / 2)


def fit_profile(identity, sweeps, static):
    profile = dict(schema=SCHEMA, profile_id=uuid4().hex, identity=identity, joints={}, validation={})
    for side, offset in zip(SIDES, (0, 7)):
        joints, before, after = [], [], []
        for axis, passes in enumerate(sweeps):
            pair = [matched_sweep(p['forward'], p['reverse'], offset + axis, p['speed']) for p in passes]
            joint = dict(name=ARM_NAMES[offset + axis], enabled=False, coulomb_Nm=0., viscous_Nm_s_rad=0.,
                         speed_min_rad_s=0., speed_max_rad_s=0.,
                         paired_counts=[len(rows) for rows in pair], reason='insufficient_pairs',
                         settled_half_difference_Nm=static_half_difference(static[axis], offset + axis))
            joints.append(joint)
            if len(pair) != 3 or min(map(len, pair)) < 4:
                continue
            training = np.stack((np.median(pair[0], axis=0), np.median(pair[2], axis=0)))
            if training[1, 0] - training[0, 0] < .012:
                joint['reason'] = 'insufficient_speed_span'
                continue
            coulomb, viscous = fit_nonnegative(training[:, 0], training[:, 1])
            velocity, holdout = pair[1].T
            if not training[0, 0] < np.median(velocity) < training[1, 0]:
                joint['reason'] = 'holdout_speed_not_between_training_speeds'
                continue
            effective = np.r_[pair[0][:, 0], pair[2][:, 0]]
            joint.update(enabled=True, coulomb_Nm=float(coulomb), viscous_Nm_s_rad=float(viscous),
                         speed_min_rad_s=float(effective.min()), speed_max_rad_s=float(effective.max()))
            corrected = holdout - np.array([friction_torque([dq], [joint])[0] for dq in velocity])
            rms_before = float(np.sqrt(np.mean(holdout ** 2)))
            rms_after = float(np.sqrt(np.mean(corrected ** 2)))
            enabled = rms_after < rms_before
            joint.update(enabled=enabled, holdout_before_Nm=rms_before, holdout_after_Nm=rms_after,
                         reason='validated' if enabled else 'holdout_not_improved')
            before.extend(holdout)
            after.extend(corrected if enabled else holdout)
        profile['joints'][side] = joints
        profile['validation'][side] = {'enabled_joints': sum(joint['enabled'] for joint in joints),
            'joint_rms_before_Nm': float(np.sqrt(np.mean(np.square(before)))) if before else None,
            'joint_rms_after_Nm': float(np.sqrt(np.mean(np.square(after)))) if after else None}
    return profile


def friction_torque(velocity, joints):
    """Fade below the measured range and cap the model above it."""
    torque = np.zeros(len(joints))
    for axis, (dq, joint) in enumerate(zip(velocity, joints)):
        if joint['enabled'] and abs(dq) > ZERO_SPEED_RAD_S:
            low, high = joint['speed_min_rad_s'], joint['speed_max_rad_s']
            magnitude = min(abs(dq), high)
            weight = min(1., (magnitude - ZERO_SPEED_RAD_S) / max(low - ZERO_SPEED_RAD_S, 1e-6))
            torque[axis] = np.sign(dq) * weight * (joint['coulomb_Nm'] + joint['viscous_Nm_s_rad'] * magnitude)
    return torque


def project_wrench(torque, wrist, jacobian, transform, convention):
    estimate = estimate_wrench(jacobian, torque)
    if not estimate.valid:
        raise ValueError('末端力反演条件不满足')
    sign = -1. if convention == 'support_delta' else 1.
    return sign * wrench_in_sensor_frame(estimate.wrench, wrist, wrist @ transform)


def compatibility(model, flange, robot_id, fixture):
    if not robot_id:
        return None
    # The browser uses this ID to restore its existing per-robot zero independently of the fit model.
    platform = sha256(('x2.quasistatic-wrench.v1:' + robot_id).encode()).hexdigest()
    model_hash = sha256(model.urdf.read_bytes()).hexdigest()
    frame_hash = sha256(json.dumps(flange, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    tool = sha256(str(fixture).encode()).hexdigest()
    return dict(robot=platform, model=model_hash, flange=frame_hash, fixture=tool)


class WrenchCalibration:
    def __init__(self, model, flange, directory, robot_id, fixture='stock_omnipicker_pair'):
        self.identity = compatibility(model, flange, robot_id, fixture)
        self.flange = flange
        self.model = type(model)() if self.identity is not None else None
        self.profile = None
        self.lock = Lock()
        self.path = None
        if self.identity is None:
            return
        robot = self.identity['robot']
        self.path = Path(directory) / ('friction-' + robot + '-' + self.identity['model'][:16] + '.json')
        try:
            self.profile = self.validate(json.loads(self.path.read_text(encoding='utf-8')))
        except (OSError, ValueError, TypeError, KeyError):
            pass

    def validate(self, profile):
        if not isinstance(profile, dict) or profile.get('schema') != SCHEMA:
            raise ValueError('标定文件格式无效')
        identity = profile.get('identity')
        if (self.identity is None or not isinstance(identity, dict) or
                any(identity.get(key) != self.identity[key] for key in ('robot', 'model'))):
            raise ValueError('标定文件与当前机器人或动力学模型不匹配')
        if not isinstance(profile.get('profile_id'), str) or not profile['profile_id']:
            raise ValueError('标定文件缺少标识')
        enabled = False
        for side, offset in zip(SIDES, (0, 7)):
            joints = profile['joints'][side]
            if not isinstance(joints, list) or len(joints) != 7:
                raise ValueError('标定文件需要每臂七个关节')
            for axis, joint in enumerate(joints):
                if (not isinstance(joint, dict) or joint.get('name') != ARM_NAMES[offset + axis]
                        or not isinstance(joint.get('enabled'), bool)):
                    raise ValueError('标定文件的关节顺序或启用状态无效')
                c, v, low, high = vector([joint[key] for key in (
                    'coulomb_Nm', 'viscous_Nm_s_rad', 'speed_min_rad_s', 'speed_max_rad_s')], 4)
                if c < 0 or v < 0 or not 0 <= low <= high or (joint['enabled'] and low < ZERO_SPEED_RAD_S):
                    raise ValueError('摩擦系数或采样速度无效')
                enabled |= joint['enabled']
        if not enabled:
            raise ValueError('标定文件没有通过验证的关节')
        return profile

    def save(self, profile):
        profile = self.validate(profile)
        with self.lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = None
            try:
                with NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent, delete=False) as stream:
                    temporary = Path(stream.name)
                    json.dump(profile, stream, ensure_ascii=False, allow_nan=False)
                os.replace(temporary, self.path)
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
            self.profile = profile

    def readback(self, state):
        """Run diagnostic projection only on an HTTP reader, outside the control loop."""
        with self.lock:
            return self.snapshot(state)

    def snapshot(self, state):
        profile = self.profile
        status = dict(identity=self.identity, saved=profile is not None, correction=None,
                      profile_acceptance=FRICTION_CALIBRATION)
        if profile is None:
            return status
        status.update(profile_id=profile.get('profile_id'), metrics=profile.get('validation'))
        wrench = state.get('wrench') or {}
        motion = wrench.get('calibration_motion') or {}
        if state.get('connection') != 'live' or wrench.get('torque_source') != 'measured':
            return status
        try:
            q, dq = vector(motion['q_rad'], 14), vector(motion['dq_rad_s'], 14)
            self.model.set_waist(vector(motion['waist_q_rad'], 3))
            stamp = float(wrench['available_at_s'])
            if not np.isfinite(stamp):
                return status
        except (ValueError, TypeError, KeyError):
            return status
        corrections = {}
        for side, arm in zip(SIDES, (slice(0, 7), slice(7, 14))):
            if not wrench.get('arms', {}).get(side, {}).get('valid'):
                continue
            try:
                torque = friction_torque(dq[arm], profile['joints'][side])
                correction = np.zeros(6) if not np.any(torque) else project_wrench(
                    torque, self.model.pose(q, side), self.model.jacobian(q, side),
                    self.flange['wrist_from_sensor'][side], self.flange['sensor_convention'])
                corrections[side] = vector(correction, 6).tolist()
            except (ValueError, KeyError, np.linalg.LinAlgError):
                continue
        status['correction'] = corrections or None
        status['friction_active'] = any(any(values) for values in corrections.values())
        status['applied_at_s'] = stamp
        return status
