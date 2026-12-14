import unittest
import numpy as np
from x2_kinematics.aimdk_bridge.body_zero_hold import quintic,duration,VMAX


class BodyZeroTest(unittest.TestCase):
    def test_smooth_endpoints(self):
        self.assertEqual(quintic(0),(0.,0.))
        self.assertEqual(quintic(1),(1.,0.))
        self.assertEqual(quintic(-1),(0.,0.))
        self.assertEqual(quintic(2),(1.,0.))

    def test_reference_never_overshoots_and_respects_velocity(self):
        initial=dict(leg=np.array([-.45,.71,-.52]),waist=np.array([-.12,.35,.007]))
        seconds=duration(initial)
        positions=[]
        for time in np.linspace(0,1,501):
            u,du=quintic(time);positions.append(u)
            for group,q in initial.items():
                self.assertLessEqual(float(np.max(np.abs(q*du/seconds))),VMAX[group]+1e-12)
                self.assertTrue(np.all(np.abs(q*(1-u))<=np.abs(q)+1e-12))
        self.assertTrue(np.all(np.diff(positions)>=0))


if __name__=='__main__':unittest.main()
