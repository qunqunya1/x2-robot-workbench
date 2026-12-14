import unittest
import numpy as np
from x2_kinematics.aimdk_bridge.body_zero_hold_v3 import capture_effort,torque_admissible


class BodyCaptureTest(unittest.TestCase):
    def test_measured_support_torque_is_continuous_during_gain_ramp(self):
        tau=np.array([13.,-14.,1.]);dq=np.array([-.012,.004,.012])
        for kd in (np.full(3,.5),np.array([6,12,4]),np.array([10,24,8])):
            ff=capture_effort(tau,dq,kd)
            np.testing.assert_allclose(-kd*dq+ff,tau,atol=1e-12)

    def test_preserves_load_without_expanding_total_torque_cap(self):
        limit=np.array([36.]);initial=np.array([13.])
        self.assertTrue(torque_admissible(np.array([13.]),initial,limit))
        self.assertTrue(torque_admissible(np.array([17.]),initial,limit))
        self.assertFalse(torque_admissible(np.array([19.]),initial,limit))
        self.assertFalse(torque_admissible(np.array([0.]),initial,limit))


if __name__=='__main__':unittest.main()
