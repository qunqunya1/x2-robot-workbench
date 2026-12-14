"""Identify X2 joint friction from reciprocal sweeps under one control lease."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
from time import monotonic, sleep

import numpy as np

from gravity_capture import Panel, stop_if_requested, write_json

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'x2_ultra_connector_real'))
from x2_kinematics.aimdk_bridge.dynamics import LiveWaistArmDynamics
from x2_kinematics.aimdk_bridge.protocol import ARM_NAMES
from x2_kinematics.aimdk_bridge.wrench_calibration import FRICTION_CALIBRATION, fit_profile, vector
from wrench_calibration_path import check_path

API = '/api/wrench-calibration'
POLL_SECONDS = .075
RAMP_SECONDS = .45


def sweep_plan(start, lower, upper):
    center = np.clip(start, lower, upper)
    plan = []
    for axis in range(7):
        indices = [axis, axis + 7]
        width = min(.26, min((upper - lower)[indices]) - .02)
        if width < .12:
            raise ValueError(f'第 {axis + 1} 组关节没有足够的往返行程')
        low, high = center.copy(), center.copy()
        low[indices] = np.clip(center[indices] - width / 2, lower[indices] + .01, upper[indices] - .01 - width)
        high[indices] = low[indices] + width
        plan.append((low, high, (low + high) / 2))
    return center, plan


def travel_fraction(elapsed, duration):
    ramp = RAMP_SECONDS
    elapsed = min(max(elapsed, 0.), duration)
    if elapsed < ramp:
        distance = elapsed ** 2 / (2 * ramp)
    elif elapsed > duration - ramp:
        distance = duration - ramp - (duration - elapsed) ** 2 / (2 * ramp)
    else:
        distance = elapsed - ramp / 2
    return distance / (duration - ramp)


def status(folder, message, **details):
    payload = dict(message=message, **details)
    print('WRENCH_CALIBRATION ' + json.dumps(payload, ensure_ascii=False), flush=True)
    pending = folder / 'progress.tmp'
    write_json(pending, payload)
    try:
        pending.replace(folder / 'progress.json')
    except PermissionError:
        # Windows may have the previous progress snapshot open for display.
        pass


def sample(state):
    joint = state.get('joint_capture_sample')
    waist, base = (state.get(key) or {} for key in ('waist_feedback', 'base_imu'))
    if state['connection'] != 'live' or not joint or not waist.get('fresh') or not base.get('tracking_valid'):
        return None
    try:
        return dict(stamp=int(joint['source_ns']), q=vector(state['q_rad'], 14).tolist(),
                    dq=vector(joint['velocity_rad_s'], 14).tolist(), effort=vector(joint['effort_Nm'], 14).tolist(),
                    model_gravity=vector(state['gravity_Nm'], 14).tolist(), waist=vector(waist['q_rad'], 3).tolist(),
                    gravity=vector(base['gravity_model_m_s2'], 3).tolist())
    except (KeyError, TypeError, ValueError):
        return None


class Calibration:
    def __init__(self, panel, folder):
        self.panel, self.folder = panel, folder
        self.instance, self.sequence = None, 0

    def state(self, owned=False):
        stop_if_requested(self.folder)
        state = self.panel.read(API, {'op': 'heartbeat'}) if owned else self.panel.read('/api/state')
        if state['emergency_stop']['latched']:
            raise ValueError('急停已触发')
        if self.instance and state['instance_id'] != self.instance:
            raise ValueError('机载服务已切换')
        if owned and (state['fault'] or state['control_owner'] != self.panel.client or state['control_state'] != 'armed'):
            raise ValueError(state['fault'] or '机载控制权已释放')
        return state

    def hold(self):
        try:
            self.panel.send('hold')
        except (OSError, ValueError):
            pass  # The lease watchdog also holds on disconnect or emergency stop.
        deadline = monotonic() + 1.5
        while monotonic() < deadline:
            try:
                state = self.panel.read('/api/state')
                if state['instance_id'] != self.instance or state['control_owner'] not in (None, self.panel.client):
                    break
                if state['control_owner'] is None and state['control_state'] == 'holding':
                    return True
                if state['emergency_stop']['latched']:
                    break
            except (OSError, ValueError):
                pass
            sleep(.05)
        print('保持回读未确认', flush=True)
        return False

    def send_target(self, target):
        stop_if_requested(self.folder)
        self.sequence += 1
        self.panel.send('targets', sequence=self.sequence, q_rad=target.tolist())

    def park(self, target, travel_seconds, record=False):
        self.send_target(target)
        deadline = monotonic() + travel_seconds + 5.
        quiet_since, rows, last_stamp = None, [], 0
        while monotonic() < deadline:
            cycle = monotonic()
            state = self.state(owned=True)
            row = sample(state)
            if row and row['stamp'] > last_stamp:
                last_stamp = row['stamp']
                reference = vector(state['trajectory_rad'], 14)
                if (np.max(np.abs(reference - target)) < .004 and np.max(np.abs(row['dq'])) < .035
                        and state['waist_feedback'].get('stationary')):
                    quiet_since = cycle if quiet_since is None else quiet_since
                    if record and cycle - quiet_since >= .25:
                        rows.append(row)
                    if (not record and cycle - quiet_since >= .25 or
                            record and cycle - quiet_since >= .65 and len(rows) >= 4):
                        return rows
                else:
                    quiet_since, rows = None, []
            sleep(max(0., POLL_SECONDS - (monotonic() - cycle)))
        if record:
            return []
        raise ValueError('往返起点未停稳，无法采集恒速段')

    def sweep(self, start, target, speed):
        distance = np.max(np.abs(target - start))
        duration = distance / speed + RAMP_SECONDS
        began, rows, last_stamp = monotonic(), [], 0
        while True:
            cycle = monotonic()
            elapsed = cycle - began
            self.send_target(start + (target - start) * travel_fraction(elapsed, duration))
            state = self.state(owned=True)
            row = sample(state)
            if row and row['stamp'] > last_stamp and state['waist_feedback'].get('stationary'):
                rows.append(row)
                last_stamp = row['stamp']
            if elapsed >= duration:
                return rows
            sleep(max(0., POLL_SECONDS - (monotonic() - cycle)))

    def run(self):
        state = self.state()
        self.instance = state['instance_id']
        calibration = state.get('wrench_calibration') or {}
        identity = calibration.get('identity')
        model = LiveWaistArmDynamics()
        if (calibration.get('profile_acceptance') != FRICTION_CALIBRATION or not identity or
                identity['model'] != sha256(model.urdf.read_bytes()).hexdigest()):
            raise ValueError('机载标定版本或动力学模型不匹配')
        if tuple(state['joint_names']) != tuple(ARM_NAMES):
            raise ValueError('机载关节顺序与标定模型不匹配')
        lower, upper, start = (vector(state[key], 14) for key in ('lower_rad', 'upper_rad', 'q_rad'))
        speed = float(state.get('velocity_limit_rad_s', .15))
        if not np.isfinite(speed) or speed <= 0.:
            raise ValueError('机载关节限速无效')
        center, plan = sweep_plan(start, lower, upper)
        speeds = [min(speed, .15) * ratio for ratio in (.36, .60, .84)]
        if speeds[0] < .025 or speeds[2] - speeds[0] < .022:
            raise ValueError('机载速度范围不足，无法区分库仑与黏性摩擦')
        status(self.folder, '正在预检双臂逐关节往返路径…')
        path = [start, center]
        for low, high, middle in plan:
            path.extend((low, high, low, middle, high, middle, center))
        check_path(state, path)
        write_json(self.folder / 'plan.json', dict(speed_rad_s=speeds, points_rad=[q.tolist() for q in path]))
        self.panel.token = self.panel.read('/api/session')['token']
        if self.state()['selected_control_mode'] != 'joint':
            self.panel.send('control_mode', control_mode='joint')
            deadline = monotonic() + 2.
            while self.state()['selected_control_mode'] != 'joint':
                if monotonic() >= deadline:
                    raise ValueError('机载未确认切换关节模式')
                sleep(.05)
        sweeps, static = [], []
        try:
            stop_if_requested(self.folder)
            self.panel.send('arm')
            deadline = monotonic() + 2.
            while self.state()['control_owner'] != self.panel.client:
                if monotonic() >= deadline:
                    raise ValueError('机载未授予标定控制权')
                sleep(.04)
            start = vector(self.state(owned=True)['q_rad'], 14)
            self.park(center, np.max(np.abs(start - center)) / speed)
            for index, (low, high, middle) in enumerate(plan, 1):
                passes = []
                sweeps.append(passes)
                for level, velocity in enumerate(speeds, 1):
                    status(self.folder, f'摩擦采集 · 双臂关节组 {index}/7 · 速度 {level}/3')
                    self.park(low, np.max(np.abs(low - center)) / speed)
                    forward = self.sweep(low, high, velocity)
                    self.park(high, .5)
                    reverse = self.sweep(high, low, velocity)
                    passes.append(dict(speed=velocity, forward=forward, reverse=reverse))
                    write_json(self.folder / f'axis_{index:02d}.json', dict(sweeps=passes))
                status(self.folder, f'静摩擦对照 · 双臂关节组 {index}/7')
                self.park(low, .5)
                from_low = self.park(middle, np.max(high - middle) / speed, record=True)
                self.park(high, np.max(high - middle) / speed)
                from_high = self.park(middle, np.max(high - middle) / speed, record=True)
                static.append((from_low, from_high))
                write_json(self.folder / f'axis_{index:02d}.json', dict(sweeps=passes, static=static[-1]))
                self.park(center, np.max(np.abs(middle - center)) / speed)
        finally:
            held = self.hold()
        if not held:
            raise ValueError('未确认双臂已进入保持')
        stop_if_requested(self.folder)
        profile = fit_profile(identity, sweeps, static)
        write_json(self.folder / 'candidate.json', profile)
        validated = sum(arm['enabled_joints'] for arm in profile['validation'].values())
        if not validated:
            raise ValueError('没有关节通过留出速度验证，请查看采样与候选结果')
        self.state()
        self.panel.read(API, profile)
        write_json(self.folder / 'accepted.json', profile)
        status(self.folder, f'摩擦标定已保存 · {validated}/14 个关节启用', friction_rms_Nm=profile['validation'], done=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('port', type=int)
    args = parser.parse_args()
    try:
        Calibration(Panel(args.port, timeout=.35), args.folder).run()
    except (OSError, ValueError, KeyError, TypeError, np.linalg.LinAlgError) as error:
        status(args.folder, '标定停止 · ' + str(error), error=True)
        raise SystemExit(1) from None


if __name__ == '__main__':
    main()
