"""Windows-side X2 gravity test. Uses only the existing Dashboard connection."""

import argparse
import json
from pathlib import Path
import secrets
import sys
from time import monotonic, sleep
from urllib.error import HTTPError
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

import numpy as np


JOINT = 'left_shoulder_pitch_joint'
SETTLE_NS = 2_000_000_000
CAPTURE_NS = 3_000_000_000
POLL_S = .095
HEARTBEAT_S = .14
MAX_SAMPLE_GAP_NS = 260_000_000
MIN_POINT_SEPARATION_RAD = np.deg2rad(3.)
REFERENCE_SPEED_RAD_S = .06
REFERENCE_LOOKAHEAD_RAD = .041


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class StartPoseChanged(ValueError):
    pass


class FeedbackTimestampGap(ValueError):
    pass


class Panel:
    def __init__(self, port, *, timeout=.24):
        if port != 8765:
            raise ValueError('实机重力采集只使用工作台的本地实机端口。')
        self.origin = f'http://127.0.0.1:{port}'
        self.timeout = timeout
        self.opener = build_opener(ProxyHandler({}), NoRedirect())
        self.client = 'x2-workbench-gravity-' + secrets.token_hex(10)
        self.token = None

    def read(self, path='/api/gravity/state', fields=None):
        data, headers = None, {}
        if fields is not None:
            data = json.dumps(dict(client_id=self.client, **fields), allow_nan=False).encode()
            headers = {'Content-Type': 'application/json', 'Origin': self.origin, 'X-Panel-Token': self.token}
        try:
            with self.opener.open(Request(self.origin + path, data=data, headers=headers), timeout=self.timeout) as response:
                body = json.load(response)
        except HTTPError as error:
            if path == '/api/gravity/state' and error.code == 404:
                raise ValueError('已连接的机载面板需要重力采集更新。') from None
            try:
                info = json.loads(error.read(8192))
            except ValueError:
                info = {}
            if path == '/api/camera/state' and error.code == 503 and info.get('running') is False:
                return info
            raise ValueError(info.get('error') or f'面板请求失败 HTTP {error.code}') from None
        if not isinstance(body, dict) or fields is not None and body.get('accepted') is not True:
            raise ValueError('面板未确认请求。')
        return body

    def send(self, op, **fields):
        self.read('/api/command', dict(op=op, **fields))

    def camera_idle(self):
        if self.read('/api/camera/state').get('running') is not False:
            raise ValueError('请在控制面板关闭机载 RGB-D 预览，再开始重力采集。')


def body_start_blocker(body):
    if body.get('fault'):
        return '腰腿保持故障：' + str(body['fault'])
    if not body.get('active') or body.get('phase') != 'holding_zero':
        return '正式采集需要腰腿进入「零位保持」。请在现场确认可回零后，使用控制面板的「一键腰腿回零并保持」。'
    return None


def guard(state, owner=None, instance=None, *, preview=False):
    if (state.get('backend') != 'robot' or not state.get('instance_id') or
            instance is not None and state['instance_id'] != instance):
        raise ValueError('实机面板实例已变化。')
    if state.get('fault') or state.get('error') or state.get('arm_blocked'):
        raise ValueError(str(state.get('fault') or state.get('error') or state.get('arm_blocked')))
    valid_phase = ('holding', 'idle') if owner is None else ('armed',)
    if state['control_owner'] != owner or state['control_state'] not in valid_phase:
        raise ValueError('双臂控制权不可用或已释放。')
    if (state['selected_control_mode'] != 'joint' or
            owner is not None and state['active_control_mode'] != 'joint' or
            not state['control_available'] or state['emergency_stop']['latched'] or state['joint_limit_violations']):
        raise ValueError('关节模式、急停或限位状态不允许继续。')
    if not 0 < state['velocity_limit_rad_s'] <= .15:
        raise ValueError('当前关节速度上限不适用于重力采集。')
    if owner is None and not state['can_arm']:
        failed = [row['label'] for row in state['startup_checks'] if not row['ok']]
        raise ValueError('实机预检未通过：' + '、'.join(failed))
    body, waist, imu = (state[name] for name in ('body_zero', 'waist_feedback', 'base_imu'))
    if not waist['valid']:
        raise ValueError('腰部关节反馈无效。')
    if not preview:
        blocker = body_start_blocker(body)
        if blocker:
            raise ValueError(blocker)
    payload = state['gripper_payload']
    if any(payload['selected'].values()) or any(payload['active'].values()):
        raise ValueError('空腕测试要求左右臂的「重力补偿载荷」均为「不带夹爪」，并已生效。')
    age = state['feedback_stream_age_ms']
    if (state['connection'] != 'live' or age is None or not 0 <= age <= state['feedback_timeout_ms'] or
            (state.get('arm_feedback_recovery') or {}).get('waiting')):
        raise ValueError('手臂实时反馈失效。')
    if not waist['fresh'] or not waist['stationary'] or not imu['tracking_valid']:
        issues = []
        if not waist['fresh'] or not waist['stationary']:
            issues.append((waist.get('reason'), 'waist_feedback_missing_or_stale', '腰部反馈失效'))
        if not imu['tracking_valid']:
            issues.append((imu.get('reason'), '胯部 IMU 反馈过期', 'IMU 反馈失效'))
        detail = '、'.join(reason or label for reason, _, label in issues)
        if owner is not None and all(reason == stale for reason, stale, _ in issues):
            raise FeedbackTimestampGap(detail)
        raise ValueError(detail)
    q = np.asarray(state['q_rad'], dtype=float)
    sample = state['gravity_sample'] or {}
    if (q.shape != (14,) or not np.isfinite(q).all() or state['joint_names'][0] != JOINT or
            sample.get('joint') != JOINT or int(sample['source_ns']) <= 0 or
            sample['position_rad'] != q[0] or
            not np.isfinite([sample[k] for k in ('position_rad','velocity_rad_s','effort_Nm','model_gravity_Nm')]).all()):
        raise ValueError('关节和力矩反馈不可用。')
    return q, sample


def prepare(panel, folder):
    state = panel.read()
    guard(state, preview=True)
    panel.camera_idle()
    from gravity_geometry import preflight
    plan = preflight(state)
    plan['start_blocker'] = body_start_blocker(state['body_zero'])
    write_json(folder / 'plan.json', plan)


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def stop_if_requested(folder):
    if (folder / 'ABORT').exists():
        raise ValueError('操作者请求停止。')


def execute(panel, folder, rows, complete, *, first_point=1):
    from gravity_geometry import TARGET_DEG

    plan = json.loads((folder / 'plan.json').read_text(encoding='utf-8'))
    if plan['target_deg'] != list(TARGET_DEG):
        raise ValueError('预检目标已变化，请重新预检。')
    start, bounds, instance = np.array(plan['start_q_rad']), np.deg2rad(plan['corridor_deg']), plan['instance']
    stop_if_requested(folder)
    panel.camera_idle()
    initial = panel.read()
    q, _ = guard(initial, instance=instance)
    if (initial['joint_names'] != plan['joint_names'] or np.max(np.abs(q-start)) > .003 or
            np.max(np.abs(np.array(initial['waist_feedback']['q_rad']) - plan['waist_rad'])) > .012):
        raise StartPoseChanged('实测手臂或腰部位姿在检查期间发生变化。')
    panel.token = panel.read('/api/session')['token']
    last_stamp = 0
    hold = None
    stop_if_requested(folder)
    try:
        panel.send('arm')
        deadline = monotonic() + .55
        while True:
            stop_if_requested(folder)
            state = panel.read()
            if state.get('control_owner') == panel.client:
                q, _ = guard(state, panel.client, instance)
                if np.max(np.abs(q-start)) > .009:
                    raise ValueError('接管时位姿偏离预检起点。')
                break
            if state.get('fault') or state.get('error') or monotonic() >= deadline:
                raise ValueError('实机面板未授予双臂控制权。')
            sleep(.035)

        previous_point, sequence = None, 0
        reference = float(state['goal_rad'][0])
        for group, degrees in enumerate(TARGET_DEG[first_point-1:], first_point):
            status('移至第 {} / 6 点（{:.2f}°）'.format(group, degrees), group - 1)
            target = np.deg2rad(degrees)
            stop_if_requested(folder)
            last_contact = last_cycle = monotonic()
            deadline = last_cycle + 25.
            window, stable_since, record_from, recorded, feedback_gap = [], None, None, [], None
            while monotonic() < deadline:
                cycle = monotonic()
                stop_if_requested(folder)
                state = panel.read()
                try:
                    q, sample = guard(state, panel.client, instance)
                except FeedbackTimestampGap as error:
                    feedback_gap = cycle if feedback_gap is None else feedback_gap
                    if monotonic() - feedback_gap > .18 or monotonic() - last_contact > .36:
                        raise ValueError('腰部或 IMU 反馈未及时恢复：' + str(error)) from error
                    # Wait for a new, valid snapshot before issuing any command.
                    window, stable_since, record_from, recorded = [], None, None, []
                    sleep(.035)
                    continue
                if feedback_gap is not None:
                    last_cycle, feedback_gap = cycle, None
                track = np.asarray(state['trajectory_rad'])
                if (not bounds[0] <= q[0] <= bounds[1] or
                        abs(q[1]-start[1]) > .008 or np.max(np.abs(q[1:] - start[1:])) > .025 or
                        np.max(np.abs(np.array(state['waist_feedback']['q_rad']) - plan['waist_rad'])) > .025 or
                        state['gripper_commands_sent'] != initial['gripper_commands_sent']):
                    raise ValueError('实测位姿或夹爪状态超出本次路径预检范围。')
                tracking = np.abs(track-q)
                if np.max(tracking) > .048:
                    joint = int(np.argmax(tracking))
                    raise ValueError(f"关节跟踪误差触发保护：{state['joint_names'][joint]}，{np.rad2deg(tracking[joint]):.2f}°。")
                remaining = target - reference
                direction = np.sign(remaining)
                travel = min(abs(remaining), REFERENCE_SPEED_RAD_S*min(cycle-last_cycle, .15),
                             max(0., REFERENCE_LOOKAHEAD_RAD - direction*(reference-q[0])))
                last_cycle = cycle
                if travel > 1e-6:
                    reference += direction*travel
                    command = start.copy()
                    command[0] = reference
                    sequence += 1
                    stop_if_requested(folder)
                    panel.send('targets', sequence=sequence, q_rad=command.tolist())
                    last_contact = monotonic()
                if cycle - last_contact >= HEARTBEAT_S:
                    stop_if_requested(folder)
                    panel.send('heartbeat')
                    last_contact = monotonic()
                stamp = int(sample['source_ns'])
                if stamp < last_stamp:
                    raise ValueError('实机关节时间戳回退。')
                if stamp > last_stamp:
                    if window and stamp - last_stamp > MAX_SAMPLE_GAP_NS:
                        stable_since, window, record_from, recorded = None, [], None, []
                    last_stamp = stamp
                    window.append((stamp, q.copy()))
                    window = [v for v in window if v[0] >= stamp - 550_000_000]
                    stable = (len(window) >= 3 and stamp-window[0][0] >= 235_000_000 and
                              np.max(np.ptp([v[1] for v in window], axis=0)) <= .006 and
                              abs(reference-target) < 1e-5 and abs(track[0]-target) <= .004 and
                              abs(sample['velocity_rad_s']) <= .035)
                    row = dict(sample, group='', target_deg=degrees)
                    rows.append(row)
                    if not stable:
                        if record_from is not None:
                            raise ValueError(f'第 {group} 点录制中未持续停稳。')
                        stable_since = None
                    elif stable_since is None:
                        stable_since = stamp
                    elif record_from is None and stamp-stable_since >= SETTLE_NS:
                        record_from = stamp
                        recorded.append(row)
                        status(f'正在记录第 {group} / 6 点', group - 1)
                    elif record_from is not None:
                        recorded.append(row)
                        if stamp-record_from >= CAPTURE_NS:
                            if len(recorded) < 15:
                                raise ValueError(f'第 {group} 点有效样本不足。')
                            measured = float(np.mean([item['position_rad'] for item in recorded]))
                            if previous_point is not None and measured - previous_point < MIN_POINT_SEPARATION_RAD:
                                raise ValueError(f'第 {group} 点和上一点的实测角度间隔不足。')
                            for item in recorded:
                                item['group'] = group
                            previous_point = measured
                            complete.append(group)
                            status(f'已记录 {group} / 6 点', group)
                            break
                sleep(max(0., POLL_S - (monotonic() - cycle)))
            else:
                raise ValueError(f'第 {group} 点未在限时内停稳并完成录制。')
    finally:
        # The Dashboard owns the lease watchdog and automatic hold on disconnect.
        # Keep this transport alive until our hold has been acknowledged.
        try:
            hold = panel.read()
            if hold['instance_id'] == instance and hold['control_owner'] == panel.client:
                panel.send('hold')
                deadline = monotonic() + .65
                while hold['control_owner'] == panel.client and monotonic() < deadline:
                    sleep(.045)
                    hold = panel.read()
        except (OSError, ValueError) as error:
            print(f'保持回读失败：{error}', flush=True)
        write_json(folder / 'end_state.json', {k: hold.get(k) for k in ('instance_id','control_state','control_owner','fault','q_rad')} if hold else {})
    if (not hold or hold.get('instance_id') != instance or hold.get('control_state') != 'holding' or
            hold.get('control_owner') is not None):
        raise ValueError('未确认实机已释放本次控制权并进入保持。')


def status(message, count):
    print('GRAVITY_STATUS ' + json.dumps(dict(message=message, count=count), ensure_ascii=False), flush=True)


def run(panel, output, rows, complete, *, first_point=1):
    for attempt in range(3):
        stop_if_requested(output)
        status('正在检查实测起点和六点路径…' if attempt == 0 else '起点有变化，正在按最新反馈检查路径…', 0)
        prepare(panel, output)
        try:
            execute(panel, output, rows, complete, first_point=first_point)
            return
        except StartPoseChanged:
            if attempt == 2:
                raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('run', 'prepare', 'execute'))
    parser.add_argument('output', type=Path)
    parser.add_argument('port', type=int)
    args = parser.parse_args()
    panel = Panel(args.port)
    if args.operation == 'prepare':
        prepare(panel, args.output)
        return
    rows, complete, failure = [], [], None
    try:
        if args.operation == 'run':
            run(panel, args.output, rows, complete)
        else:
            execute(panel, args.output, rows, complete)
    except (ValueError, OSError, KeyError) as error:
        failure = str(error)
    from gravity_report import export
    export(args.output, rows, complete, failure)
    if failure:
        raise ValueError(failure)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError) as error:
        print(str(error), file=sys.stderr, flush=True)
        sys.exit(1)
