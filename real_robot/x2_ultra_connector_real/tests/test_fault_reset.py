import unittest
import numpy as np
from tests.test_joint_panel import setup,NOW,SOURCE


class ManualRearmTests(unittest.TestCase):
    def faulted(self):
        e,s,p=setup('web');p.step(.004,NOW,SOURCE)
        s.submit(dict(op='arm',client_id='a'),NOW);e.step(NOW,SOURCE,lambda p:None)
        e.control.fail('Joint feedback is stale');s.set_owner(None,NOW)
        return e,s,p

    def test_fresh_data_does_not_automatically_resume(self):
        e,s,p=self.faulted();p.step(.004,NOW+4_000_000,SOURCE+4_000_000)
        e.step(NOW+4_000_000,SOURCE+4_000_000,lambda p:None)
        self.assertEqual(e.control.state,'fault');self.assertIsNone(s.lease()[0])

    def test_explicit_start_replaces_old_fault_from_current_pose(self):
        e,s,p=self.faulted();old=e.control
        p.step(.004,NOW+4_000_000,SOURCE+4_000_000)
        s.submit(dict(op='arm',client_id='a'),NOW+4_000_000)
        e.step(NOW+4_000_000,SOURCE+4_000_000,lambda p:None)
        self.assertIsNot(e.control,old);self.assertIsNone(e.control.fault)
        self.assertEqual(e.control.state,'armed')
        np.testing.assert_allclose(e.control.position,p.q)
        self.assertNotIn('fault',[c['key'] for c in e.startup_checks(NOW+4_000_000,SOURCE+4_000_000)])

    def test_stale_retry_keeps_original_fault_and_hold(self):
        e,s,p=self.faulted();old=e.control;target=old.position.copy()
        delay=round((e.cfg['feedback_timeout_s']+.01)*1e9)
        s.submit(dict(op='arm',client_id='a'),NOW+delay)
        e.step(NOW+delay,SOURCE+delay,lambda p:None)
        self.assertIs(e.control,old);np.testing.assert_array_equal(e.control.position,target)


if __name__=='__main__':unittest.main()
