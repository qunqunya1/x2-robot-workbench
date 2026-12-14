import hashlib
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from x2_kinematics.pinocchio_backend import PinocchioDynamics, ARM_NAMES
from x2_kinematics.__main__ import DEMO_Q

ROOT = Path(__file__).resolve().parents[1]
DIRECTORY = ROOT/"models/omnipicker_candidate"


def joint_data(joint):
    return joint.attrib, [(n.tag, n.attrib) for n in joint]


class ToolCandidateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = ET.parse(ROOT/"models/x2_ultra.urdf").getroot()
        cls.candidate = ET.parse(DIRECTORY/"x2_ultra_omnipicker_candidate.urdf").getroot()
        cls.manifest = json.loads((DIRECTORY/"manifest.json").read_text(encoding="utf-8"))

    def test_original_files_and_joint_limits_are_preserved(self):
        for name, sha in self.manifest["original_sha256"].items():
            self.assertEqual(hashlib.sha256((ROOT/"models"/name).read_bytes()).hexdigest(), sha)
        for joint in self.original.findall("joint"):
            other = self.candidate.find(f"joint[@name='{joint.get('name')}']")
            self.assertEqual(joint_data(joint), joint_data(other))

    def test_terminal_inertia_replaces_hand_instead_of_adding_on_top(self):
        for side, prefix in (("left", "L_"), ("right", "R_")):
            wrist = self.candidate.find(f"link[@name='{side}_wrist_roll_link']")
            self.assertAlmostEqual(float(wrist.find("inertial/mass").get("value")), .107)
            tool_mass = sum(float(l.find("inertial/mass").get("value")) for l in self.candidate.findall("link")
                            if l.get("name", "").startswith(prefix) and l.find("inertial/mass") is not None)
            self.assertAlmostEqual(tool_mass, .41689308)
        self.assertFalse(any("wrist_roll_link.STL" in m.get("filename") for m in self.candidate.findall(".//mesh")))

    def test_model_remains_explicitly_unverified_and_no_opening_law_is_implied(self):
        self.assertFalse(self.manifest["real_robot_model_ready"])
        self.assertEqual(self.manifest["status"], "UNVERIFIED_CANDIDATE")
        for joint in self.candidate.findall("joint"):
            if joint.get("name", "").startswith(("L_", "R_")) or joint.get("name", "").endswith("claw_joint"):
                self.assertEqual(joint.get("type"), "fixed")
                self.assertIsNone(joint.find("mimic"))

    def test_model_frames_and_fourteen_arm_dofs_still_match(self):
        candidate = PinocchioDynamics(DIRECTORY/"x2_ultra_omnipicker_candidate.urdf")
        original = PinocchioDynamics(ROOT/"models/x2_ultra.urdf")
        self.assertEqual(candidate.model.nv, 14)
        self.assertEqual(tuple(candidate.joint_names), ARM_NAMES)
        q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
        for side in ("left", "right"):
            np.testing.assert_allclose(candidate.pose(q, side), original.pose(q, side), atol=1e-12)
        self.assertGreater(np.linalg.norm(candidate.gravity(q)-original.gravity(q)), .1)


if __name__ == "__main__":
    unittest.main()
