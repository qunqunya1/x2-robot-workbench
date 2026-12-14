"""Windows/local CLI. Outputs are offline proposals; there is no robot SDK."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from .core import ArmKinematics, IKOptions, cartesian_target, pose_matrix, solve_dual_arm
from .model_config import selected_urdf

ROOT = Path(__file__).resolve().parents[1]
MODEL = selected_urdf()
DEMO_Q = {
    "left": [-.4, .7, .2, -1., .1, .1, .1],
    "right": [-.4, -.7, -.2, -1., -.1, .1, -.1],
}


def describe_pose(t):
    q = Rotation.from_matrix(t[:3, :3]).as_quat()
    return dict(position_m=t[:3, 3].tolist(), quaternion_wxyz=q[[3, 0, 1, 2]].tolist(), matrix=t.tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=MODEL)
    parser.add_argument("--tool-json", type=Path, help="Optional side->tip_from_tcp matrix mapping; requires actual tool calibration for hardware use")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("inspect")
    demo = sub.add_parser("demo")
    demo.add_argument("--output", type=Path, default=ROOT/"reports"/"cartesian_demo.json")
    for name in ("fk", "step", "ik"):
        child = sub.add_parser(name)
        child.add_argument("--side", choices=("left", "right"), required=True)
        child.add_argument("--q", type=float, nargs=7, required=True, metavar="RAD")
        child.add_argument("--output", type=Path)
        if name in ("step", "ik"):
            child.add_argument("--max-seed-change-rad", type=float, default=.4)
        if name == "step":
            child.add_argument("--translation-mm", type=float, nargs=3, default=[0., 0., 0.])
            child.add_argument("--rotation-vector-deg", type=float, nargs=3, default=[0., 0., 0.])
            child.add_argument("--frame", choices=("base", "tcp"), default="base")
        if name == "ik":
            child.add_argument("--target-json", type=Path, required=True,
                               help="JSON with frame, position_m, quaternion_wxyz; frame must be torso_link")
    args = parser.parse_args()
    transforms = {}
    if args.tool_json:
        packet = json.loads(args.tool_json.read_text(encoding="utf-8"))
        transforms = {side: value["tip_from_tcp"] for side, value in packet.items() if side in ("left", "right")}
        if set(transforms) != {"left", "right"}:
            raise ValueError("Tool file must specify both left and right transforms")
    arms = {side: ArmKinematics(args.urdf, side, transforms.get(side)) for side in ("left", "right")}
    report = dict(command=args.command, robot_commands_sent=False, execution_enabled=False,
                  base_frame="torso_link", urdf=str(args.urdf.resolve()),
                  reference_points={side: arm.point_label for side, arm in arms.items()},
                  tool_calibration_verified=False, collision_checked=False,
                  scope="Offline arm kinematics; gravity compensation and hardware control are outside this step")
    success = True
    if args.command == "inspect":
        report["arms"] = {side: dict(joint_names=arm.joint_names, lower_rad=arm.lower.tolist(),
                                    upper_rad=arm.upper.tolist()) for side, arm in arms.items()}
    elif args.command == "demo":
        targets = {side: cartesian_target(arm.fk(DEMO_Q[side]), [.004, 0., .002],
                                         [0., np.deg2rad(1.), 0.], "base") for side, arm in arms.items()}
        pair = solve_dual_arm(arms, targets, DEMO_Q)
        success = pair["success"]
        report.update(success=success, q_seed_rad=DEMO_Q,
                      targets={side: describe_pose(target) for side, target in targets.items()},
                      results={side: result.as_dict() for side, result in pair["results"].items()},
                      accepted_q_rad={side: q.tolist() for side, q in pair["accepted_q_rad"].items()} if success else None)
    else:
        arm = arms[args.side]
        current = arm.fk(args.q)
        report.update(side=args.side, joint_names=arm.joint_names, current_pose=describe_pose(current))
        if args.command == "fk":
            report["jacobian_linear_then_angular"] = arm.jacobian(args.q).tolist()
        else:
            if args.command == "step":
                target = cartesian_target(current, np.asarray(args.translation_mm)/1000.,
                                          np.deg2rad(args.rotation_vector_deg), args.frame)
            else:
                packet = json.loads(args.target_json.read_text(encoding="utf-8"))
                if packet.get("frame") != arm.base_link:
                    raise ValueError("Target frame must explicitly equal torso_link")
                target = pose_matrix(packet["position_m"], packet["quaternion_wxyz"])
            result = arm.ik(target, args.q, IKOptions(max_seed_change_rad=args.max_seed_change_rad))
            success = result.success
            report.update(success=success, target_pose=describe_pose(target), result=result.as_dict(),
                          accepted_q_rad=result.q_rad.tolist() if success else None)
    if getattr(args, "output", None):
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if success else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError) as exc:
        print(json.dumps(dict(error=str(exc), execution_enabled=False), ensure_ascii=False), file=sys.stderr)
        sys.exit(2)
