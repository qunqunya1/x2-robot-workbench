"""One bounded empty-gripper opening test through the existing panel.

Dry-run by default. Never arms, rebases or sends an arm target, and never closes
the gripper. Only use after human authorization for the actual physical test.
"""
import argparse
import json
from pathlib import Path
import time
import urllib.request


class Panel:
    def __init__(self):
        self.base = 'http://127.0.0.1:8765'
        self.token = None
    def state(self):
        with urllib.request.urlopen(self.base+'/api/state', timeout=1.) as response:
            return json.load(response)
    def send(self, message):
        if message.get('op') != 'gripper_target':
            raise ValueError('This tester only accepts a gripper_target operation')
        if self.token is None:
            with urllib.request.urlopen(self.base+'/api/session', timeout=1.) as response:
                self.token = json.load(response)['token']
        request = urllib.request.Request(self.base+'/api/command', data=json.dumps(message).encode(),
            headers={'Content-Type':'application/json', 'Origin':self.base, 'X-Panel-Token':self.token})
        with urllib.request.urlopen(request, timeout=1.) as response:
            return json.load(response)


def check(state, expected_instance, side):
    if state.get('instance_id') != expected_instance:
        raise ValueError('Panel instance changed')
    if state.get('control_owner') is not None:
        raise ValueError('Another client owns the robot; no takeover')
    if not state.get('gripper_available'):
        raise ValueError('Existing gripper transport is unavailable')
    hand = state['grippers']['sides'][side]
    if not hand.get('ready') or not hand.get('fresh') or hand.get('faultcode') != 0:
        raise ValueError('Gripper feedback is invalid, stale or faulted')
    if not isinstance(hand.get('position'), (int, float)) or not 0 <= hand['position'] <= 1:
        raise ValueError('Invalid normalized gripper feedback')
    return hand


def run(panel, expected_instance, side, delta=.1, execute=False, timeout_s=3.):
    if side not in ('left', 'right') or not 0 < delta <= .1:
        raise ValueError('Opening step must be positive and at most 10%')
    before = panel.state()
    hand = check(before, expected_instance, side)
    target = float(hand['position'])+delta
    if target > 1:
        raise ValueError('Opening target exceeds normalized range')
    message = dict(op='gripper_target', client_id='xlq-bounded-gripper-test', side=side,
                   opening=target, sequence=time.time_ns())
    result = dict(side=side, start_position=hand['position'], target_position=target,
        instance_id=expected_instance, executed=False, requests_sent=0, arm_requests_sent=0,
        arm_fault_before=before.get('fault'), gripper_commands_before=before.get('gripper_commands_sent'),
        message=message, samples=[])
    if not execute:
        return result
    # Revalidate just before sending; no retry on uncertain delivery.
    fresh = panel.state()
    current = check(fresh, expected_instance, side)
    if abs(current['position']-hand['position']) > .01:
        raise ValueError('Gripper moved after preparing the bounded test')
    panel.send(message)
    result.update(executed=True, requests_sent=1)
    started = time.monotonic()
    while time.monotonic()-started < timeout_s:
        time.sleep(.05)
        after = panel.state()
        sample = dict(elapsed_s=time.monotonic()-started, hand=after['grippers']['sides'][side],
                      error=after.get('gripper_error'), gripper_commands_sent=after.get('gripper_commands_sent'))
        result['samples'].append(sample)
        current = check(after, expected_instance, side)
        if sample['error']:
            result['success'] = False
            result['reason'] = sample['error']
            return result
        if abs(current['position']-target) <= .02:
            result.update(success=True, actual_position=current['position'],
                gripper_commands_after=after.get('gripper_commands_sent'), arm_fault_after=after.get('fault'))
            return result
    result.update(success=False, reason='No target-reaching feedback within timeout; no further command sent')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expected-instance', required=True)
    parser.add_argument('--side', choices=('left','right'), required=True)
    parser.add_argument('--delta', type=float, default=.1)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    a = parser.parse_args()
    if a.output.exists():
        raise FileExistsError(a.output)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    # Reserve the report before any action, so a disk error cannot follow a move.
    with a.output.open('x', encoding='utf-8') as stream:
        json.dump(dict(status='starting', execute_requested=a.execute), stream)
    try:
        result = run(Panel(), a.expected_instance, a.side, a.delta, a.execute)
    except Exception as error:
        result = dict(success=False, error=repr(error), execution_status='unknown if exception followed send; inspect live feedback',
                      arm_requests_sent=0, no_automatic_retry=True)
    a.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ('samples','message')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
