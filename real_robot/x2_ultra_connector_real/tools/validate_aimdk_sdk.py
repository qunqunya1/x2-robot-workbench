"""Inspect the OWN SDK and serialize messages without initializing ROS."""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk-root", type=Path, default=Path("/workspace/sdk"))
    parser.add_argument("--output", type=Path, default=ROOT/"reports/aimdk_bridge_115/sdk_contract.json")
    parser.add_argument("--record", action="store_true", help="Record successful ABI check in THIS project's runtime config")
    args = parser.parse_args()
    sdk = args.sdk_root.resolve()
    if sdk not in (Path("/workspace/sdk"), Path("/home/agi/xlq-dev/sdk")):
        raise ValueError("Use the xlq-owned SDK copy, not firmware/other SDK directories")
    import numpy as np
    import pinocchio
    import scipy
    import aimdk_msgs
    from aimdk_msgs.msg import JointCommandArray, JointCommand, JointStateArray, JointState
    from rclpy.serialization import serialize_message, deserialize_message
    from x2_kinematics.aimdk_bridge.protocol import verify_sdk_types, build_command, ARM_NAMES
    schema = verify_sdk_types(JointCommandArray, JointCommand, JointStateArray, JointState)
    command = build_command(JointCommandArray, JointCommand, q_target=np.zeros(14), kp=np.ones(14),
                            kd=np.ones(14)*.2, extra=np.linspace(-.6, .6, 14),
                            source_ns=1_800_000_000_000_000_000, sequence=7)
    restored = deserialize_message(serialize_message(command), JointCommandArray)
    assert [j.name for j in restored.joints] == list(ARM_NAMES)
    np.testing.assert_allclose([j.effort for j in restored.joints], np.linspace(-.6, .6, 14))
    assert restored.header.sequence == 7
    files = ["version", "src/py_examples/py_examples/motocontrol.py",
             "src/examples/src/hal/motocontrol.cpp",
             "src/aimdk_msgs/interface/robot/hal/msg/JointCommand.msg",
             "src/aimdk_msgs/interface/robot/hal/msg/JointCommandArray.msg",
             "src/aimdk_msgs/interface/robot/hal/msg/JointState.msg",
             "src/aimdk_msgs/interface/robot/hal/msg/JointStateArray.msg",
             "src/aimdk_msgs/interface/robot/common/msg/MessageHeader.msg"]
    hashes = {f: hashlib.sha256((sdk/f).read_bytes()).hexdigest() for f in files}
    example = (sdk/"src/py_examples/py_examples/motocontrol.py").read_text()
    assert all(name in example for name in ARM_NAMES)
    report = dict(target_robot_release="1.1.5", sdk_version=(sdk/"version").read_text().strip(),
                  sdk_root=str(sdk), sdk_files_sha256=hashes, actual_generated_schema=schema,
                  message_serialization_roundtrip_passed=True, actual_onboard_sdk_compatible=True,
                  python=sys.version.split()[0], architecture=platform.machine(),
                  pinocchio=pinocchio.__version__, numpy=np.__version__, scipy=scipy.__version__,
                  aimdk_msgs_loaded_from=str(aimdk_msgs.__file__),
                  ros_initialized=False, hardware_publishers_created=0, robot_commands_sent=False)
    output = args.output.resolve()
    allowed = (ROOT, Path("/workspace/logs"), Path("/home/agi/xlq-dev"))
    if not any(output.is_relative_to(a) for a in allowed):
        raise ValueError("Output must stay in the project/xlq workspace")
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError("Preserve existing SDK evidence; select a fresh --output")
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    if args.record:
        path = ROOT/"configs/aimdk_1_1_5.json"
        cfg = json.loads(path.read_text(encoding="utf-8"))
        cfg["actual_onboard_sdk_verified"] = True
        cfg["sdk_contract_receipt"] = str(output)
        # No other confirmations are enabled by this ABI check.
        path.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
