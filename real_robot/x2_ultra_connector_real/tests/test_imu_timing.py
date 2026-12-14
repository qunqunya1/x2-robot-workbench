import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from monitor_imu_timing import TimingSeries

PAYLOAD=(0.,0.,0.,1.,.1,.2,.3,0.,0.,9.81)


class ImuTimingTests(unittest.TestCase):
    def test_arrival_pause_is_distinct_from_source_pause(self):
        s=TimingSeries()
        for arrival,source in ((0,1000),(2,1002),(152,1004)):
            s.add(arrival*10**6,(source+3)*10**6,source*10**6,PAYLOAD)
        r=s.summary(152*10**6)
        self.assertEqual(r['arrival_gaps']['100'],1);self.assertEqual(r['source_gaps']['100'],0)
        self.assertEqual(r['arrival_interval_ms']['max'],150.)
    def test_repeated_or_backwards_source_stamps_reported_separately(self):
        s=TimingSeries()
        for arrival,source in ((0,1000),(2,1000),(4,999)):
            s.add(arrival*10**6,source*10**6,source*10**6,PAYLOAD)
        r=s.summary(4*10**6)
        self.assertEqual(r['duplicate_source_timestamps'],1);self.assertEqual(r['backwards_source_timestamps'],1)
        self.assertEqual(r['consecutive_identical_payloads'],2)
    def test_no_messages_has_no_fabricated_timing(self):
        r=TimingSeries().summary(0)
        self.assertEqual(r['received'],0);self.assertIsNone(r['observed_hz']);self.assertIsNone(r['arrival_interval_ms'])
    def test_missing_orientation_is_not_a_bad_quaternion(self):
        s=TimingSeries();s.add(1,1,1,(0.,)*10,orientation_available=False)
        r=s.summary(1)
        self.assertEqual(r['orientation_marked_unavailable_samples'],1)
        self.assertEqual(r['quaternion_norm_outside_0p9_1p1'],0)


if __name__=='__main__':unittest.main()
