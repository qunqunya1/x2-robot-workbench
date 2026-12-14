"""Run the local numeric checks once and write a reviewable result."""
import json
import sys
import unittest
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tests.test_kinematics import KinematicsTests, METRICS


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(KinematicsTests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    report = dict(validated_at_utc=datetime.now(timezone.utc).isoformat(), success=result.wasSuccessful(),
                  tests_run=result.testsRun, failures=len(result.failures), errors=len(result.errors),
                  metrics=METRICS, robot_commands_sent=False, tcp_calibrated=False,
                  collision_checked=False, hardware_validated=False,
                  scope="Local URDF kinematic verification only; MuJoCo imports the same URDF using its independent parser")
    path = ROOT / "reports" / "local_validation.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    sys.exit(0 if result.wasSuccessful() else 1)
