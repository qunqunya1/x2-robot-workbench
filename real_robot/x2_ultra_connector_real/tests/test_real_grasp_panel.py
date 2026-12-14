"""Check generated grasp requests against the actual existing panel controller."""
import unittest
import numpy as np

from tests import test_panel_tuning
from tests.test_joint_panel import NOW, SOURCE
from x2_kinematics.aimdk_bridge.connector_grasp_adapter import local_requests


class RealGraspPanelTests(unittest.TestCase):
    def test_local_grasp_requests_produce_intended_control_frame_poses(self):
        engine, store, plant, _ = test_panel_tuning.PanelTuningTests().cartesian()
        state = engine.snapshot(NOW, SOURCE)
        tool = np.eye(4); tool[2, 3] = .08
        cal = dict(T_control_grip={s:tool.tolist() for s in ('left', 'right')})
        choices = {r:dict(T=(engine.control.anchors[s]@tool).tolist())
                   for r, s in (('plug', 'left'), ('socket', 'right'))}
        requests = local_requests(choices, cal, state)
        count = 0
        for request in requests:
            if request['op'] != 'cartesian_targets':
                continue
            engine.control.target_offsets(request['offsets'])
            np.testing.assert_allclose(engine.control.goal_poses[request['side']], request['torso_from_control'], atol=1e-13)
            count += 1
        self.assertEqual(count, 6)
        self.assertEqual(engine.motor_commands_sent, 0)
        self.assertFalse(engine.hardware_publisher_created)


if __name__ == '__main__':
    unittest.main()
