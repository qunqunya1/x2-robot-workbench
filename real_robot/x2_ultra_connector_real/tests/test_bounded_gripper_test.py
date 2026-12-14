import sys
from pathlib import Path
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from bounded_gripper_test import run


class FakePanel:
    def __init__(self): self.messages=[]; self.owner=None
    def state(self):
        return dict(instance_id='fixture', control_owner=self.owner, gripper_available=True,
            fault='historical_arm_fault', gripper_commands_sent=len(self.messages),
            grippers=dict(sides={s:dict(ready=True, fresh=True, faultcode=0,
                position=0. if not self.messages else self.messages[-1]['opening']) for s in ('left','right')}))
    def send(self, message): self.messages.append(message)


class BoundedGripperTestTests(unittest.TestCase):
    def test_default_dry_run_sends_nothing(self):
        p=FakePanel(); result=run(p, 'fixture', 'left')
        self.assertFalse(result['executed']); self.assertEqual(p.messages, [])
    def test_execute_only_opens_once_and_does_not_reset_arm_fault(self):
        p=FakePanel()
        with patch('bounded_gripper_test.time.sleep'):
            result=run(p, 'fixture', 'left', execute=True)
        self.assertTrue(result['success']); self.assertEqual(len(p.messages), 1)
        self.assertEqual(p.messages[0]['op'], 'gripper_target')
        self.assertEqual(p.messages[0]['opening'], .1)
        self.assertEqual(result['arm_requests_sent'], 0)
        self.assertEqual(result['arm_fault_before'], result['arm_fault_after'])
    def test_other_owner_and_large_or_closing_step_are_rejected(self):
        p=FakePanel(); p.owner='someone'
        with self.assertRaises(ValueError): run(p, 'fixture', 'left', execute=True)
        p.owner=None
        for delta in (-.1, .2, float('nan')):
            with self.assertRaises(ValueError): run(p, 'fixture', 'left', delta, execute=True)
        self.assertEqual(p.messages, [])


if __name__ == '__main__': unittest.main()
