import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from x2_kinematics.model_config import selected_urdf
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.simulate import build_scene, initialise, penetrating_contacts
from x2_kinematics.__main__ import DEMO_Q, MODEL
from x2_kinematics.dual_wrench import JointFeedback
from x2_kinematics.flange_sensor import VirtualFlangeSensorEstimator

ROOT = Path(__file__).resolve().parents[1]


class ActiveAssemblyTests(unittest.TestCase):
    def test_all_default_model_consumers_select_omnipicker(self):
        expected = ROOT/"models/x2_ultra_omnipicker/x2_ultra_omnipicker.urdf"
        self.assertEqual(selected_urdf(), expected)
        self.assertEqual(MODEL, expected)
        self.assertEqual(PinocchioDynamics().urdf, expected)
        with tempfile.TemporaryDirectory(prefix="x2_active_") as directory:
            model, arms, metadata = build_scene(Path(directory))
            self.assertEqual(Path(metadata["source"]), selected_urdf(collision=True))
            data, _, _ = initialise(model, arms)
            self.assertFalse(penetrating_contacts(model, data))
            self.assertEqual(model.nexclude, 2)
            self.assertEqual(model.nv, 14)

    def test_collision_policy_preserves_physical_inertias_and_geometry(self):
        root = ET.parse(selected_urdf()).getroot()
        original = ET.parse(ROOT/"models/omnipicker_candidate/x2_ultra_omnipicker_candidate.urdf").getroot()
        for link in original.findall("link"):
            other = root.find(f"link[@name='{link.get('name')}']")
            self.assertIsNotNone(other)
            for node in ("inertial/mass", "inertial/origin", "inertial/inertia"):
                a, b = link.find(node), other.find(node)
                self.assertEqual(None if a is None else a.attrib, None if b is None else b.attrib)
        for side in ("left", "right"):
            for part in ("wrist_yaw", "wrist_roll"):
                self.assertEqual(len(root.find(f"link[@name='{side}_{part}_link']").findall("collision")), 1)
        policy = json.loads((selected_urdf().parent/"collision_policy.json").read_text(encoding="utf-8"))
        self.assertEqual({(p["body1"], p["body2"]) for p in policy["excluded_pairs"]},
                         {(s+"_wrist_yaw_link", s+"_wrist_roll_link") for s in ("left", "right")})

    def test_default_flange_config_uses_selected_tool_mount(self):
        cfg = json.loads((ROOT/"configs/virtual_flange_sensor.json").read_text(encoding="utf-8"))
        manifest = json.loads((ROOT/"models/x2_ultra_omnipicker/manifest.json").read_text(encoding="utf-8"))
        self.assertFalse(cfg["calibration_confirmed"])
        self.assertTrue(manifest["application_model_activated"])
        self.assertFalse(manifest["hardware_validated"])
        for side in ("left", "right"):
            np.testing.assert_allclose(cfg["wrist_from_sensor"][side], manifest["wrist_from_tool_mount"][side])
        dynamics = PinocchioDynamics()
        sensor = VirtualFlangeSensorEstimator(dynamics, wrist_from_sensor=cfg["wrist_from_sensor"])
        q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
        for k in range(6):
            result = sensor.update(JointFeedback(k*.001, q, np.zeros(14), dynamics.gravity(q)))
        np.testing.assert_allclose(result.wrench, 0, atol=1e-10)
        self.assertEqual(result.frame, "sensor-local axes, configured flange sensor origin")


if __name__ == "__main__":
    unittest.main()
