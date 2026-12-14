"""Observed-grasp targets -> existing CartesianPanelControl request contract.

Planning/rehearsal only CLI: never connects to ROS or publishes commands.
The returned preview is not a collision-checked trajectory. No automatic rebase,
arming, gain change or large-range approach is implemented in this adapter.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..core import ArmKinematics, IKOptions, rigid
from ..model_config import selected_urdf
from ..real_grasp import ROLES, digest, role_sides, select_grasps, write


def offsets_for_target(anchor, target):
    anchor, target = rigid(anchor), rigid(target)
    return np.r_[anchor[:3, :3].T@(target[:3, 3]-anchor[:3, 3]),
                  Rotation.from_matrix(anchor[:3, :3].T@target[:3, :3]).as_rotvec()]


def panel_anchors(state):
    live = state['cartesian']['live']
    if live is None:
        raise ValueError('No captured Cartesian controller anchor; preview only')
    result = {}
    for side in ('left', 'right'):
        # The pose snapshot reports goal_poses (not the interpolated target).
        goal = rigid(state['cartesian_pose']['arms'][side]['target']['torso_from_flange'])
        v = np.asarray(live['offsets'][side], float)
        if v.shape != (6,) or not np.isfinite(v).all():
            raise ValueError('Invalid panel offsets')
        anchor = goal.copy()
        anchor[:3, :3] = goal[:3, :3]@Rotation.from_rotvec(-v[3:]).as_matrix()
        anchor[:3, 3] = goal[:3, 3]-anchor[:3, :3]@v[:3]
        result[side] = anchor
    return result


def local_requests(choices, cal, state):
    """Produce all-or-nothing local request templates. Never sends them.

    Each moving arm approaches 15mm, closes, lifts 5mm and holds 2s. Other
    arm retains its last target. Current panel offset and rotation bounds apply
    to every phase; outside them, return no requests, not a clamped goal.
    """
    anchors = panel_anchors(state)
    mapping = role_sides(cal.get('role_to_arm'))
    live = state['cartesian']['live']
    reference = f"{live['started_ns']}:{live['reference_generation']}"
    limit = float(state['cartesian']['offset_limit_m'])
    rotation_limit = float(state['cartesian']['rotation_limit_rad'])
    if not np.isfinite([limit, rotation_limit]).all() or min(limit, rotation_limit) <= 0:
        raise ValueError('Invalid panel target bounds')
    offsets = {s:np.asarray(live['offsets'][s], float).copy() for s in anchors}
    requests = []
    for role in ROLES:
        side = mapping[role]
        control_from_grip = rigid(cal['T_control_grip'][side])
        grip = rigid(choices[role]['T'])
        pre = grip.copy()
        pre[:3, 3] -= pre[:3, 2]*.015
        lift = grip.copy()
        lift[:3, 3] += np.array([0., 0., .005])
        requests.append(dict(phase=role+'_open', op='gripper_target', side=side,
                             opening=float(cal.get('gripper_opening', 1.)), await_feedback=True))
        for phase, T in (('pregrasp', pre), ('descend', grip), ('lift', lift)):
            if phase == 'lift':
                requests.append(dict(phase=role+'_close', op='gripper_target', side=side,
                    opening=float(cal.get('gripper_close_target', 0.)), await_feedback=True,
                    require_visual_grasp_evidence=True,
                    note='Position alone is not proof of object contact; no simulated contact gate.'))
            control_target = T@np.linalg.inv(control_from_grip)
            value = offsets_for_target(anchors[side], control_target)
            if np.any(np.abs(value[:3]) > limit+1e-12) or np.any(np.abs(value[3:]) > rotation_limit+1e-12):
                raise ValueError('Approach exceeds current panel local range: '+role+'/'+phase+
                                 '; requires separately planned coarse approach')
            offsets[side] = value
            requests.append(dict(phase=role+'_'+phase, op='cartesian_targets', reference=reference,
                offsets={s:v.tolist() for s, v in offsets.items()}, torso_from_control=control_target.tolist(),
                side=side, await_feedback=True, position_tolerance_m=.001, angle_tolerance_rad=float(np.deg2rad(2))))
        requests.append(dict(phase=role+'_hold', op='observe', duration_s=2.,
            require_visual_lift_m=.003, max_object_relative_rotation_rad=float(np.deg2rad(3)),
            on_visual_occlusion='unknown; do not count as successful grasp'))
    return requests


def motion_blockers(cal, state):
    blockers = []
    for flag in ('camera_to_robot_measured', 'tcp_calibration_verified', 'approach_collision_checked'):
        if not cal.get(flag, False):
            blockers.append(flag+' is not verified')
    if state.get('fault') or state.get('error'):
        blockers.append('Panel reports fault/error')
    if not state.get('cartesian_pose', {}).get('fresh', False):
        blockers.append('Panel flange feedback is stale')
    if not state.get('waist_feedback', {}).get('stationary', False):
        blockers.append('Waist must remain stationary for this grasp adapter')
    if state.get('active_control_mode') != 'cartesian' or state.get('control_state') != 'armed':
        blockers.append('Cartesian controller is not armed')
    live = state.get('cartesian', {}).get('live')
    if live is None or live.get('drag_enabled', False):
        blockers.append('No fixed Cartesian reference, or drag mode is active')
    return blockers


def plan(observations, registration_file, calibration_file, panel_file, output):
    cal = json.loads(Path(calibration_file).read_text(encoding='utf-8'))
    state = json.loads(Path(panel_file).read_text(encoding='utf-8'))
    record = json.loads(Path(registration_file).read_text(encoding='utf-8'))
    hashes = record.get('source_sha256', {})
    for role in ROLES:
        path = (Path(observations)/(role+'_observations.npz')).resolve()
        if hashes.get(str(path)) != digest(path):
            raise ValueError('Registration does not belong to these exact observations: '+role)
    provenance_file = Path(observations)/'provenance.json'
    provenance = json.loads(provenance_file.read_text(encoding='utf-8'))
    if provenance.get('calibration_sha256') != digest(calibration_file):
        raise ValueError('Calibration changed after pointcloud preparation; regenerate observations')
    poses = {r:rigid(record['T_torso_body'][r]) for r in ROLES}
    q = np.asarray(state['q_rad'], float)
    if q.shape != (14,) or not np.isfinite(q).all():
        raise ValueError('Expected actual 14-joint encoder feedback')
    waist = state.get('waist_feedback', {}).get('position_rad')
    if waist is None or not np.allclose(waist, 0., atol=1e-4):
        # ArmKinematics base is torso_link below fixed waist. Camera and targets
        # are already in torso_link, so waist orientation does not enter arm FK.
        # Require torso-frame input, not a base_link pose transformed at zero waist.
        if cal.get('coordinate_frame') != 'torso_link':
            raise ValueError('Nonzero waist requires all targets in torso_link')
    qside = dict(left=q[:7], right=q[7:])
    flange = json.loads((Path(__file__).resolve().parents[2]/'configs/virtual_flange_sensor.json').read_text(encoding='utf-8'))
    arms = {s:ArmKinematics(selected_urdf(), s,
        tip_from_tcp=rigid(flange['wrist_from_sensor'][s])@rigid(cal['T_control_grip'][s])) for s in qside}
    # Check that the configured control point matches this panel's FK snapshot.
    for side in qside:
        actual = rigid(state['cartesian_pose']['arms'][side]['actual']['torso_from_flange'])
        expected = arms[side].fk(qside[side])@np.linalg.inv(rigid(cal['T_control_grip'][side]))
        if np.linalg.norm(actual[:3, 3]-expected[:3, 3]) > .001 or Rotation.from_matrix(actual[:3, :3]@expected[:3, :3].T).magnitude() > .01:
            raise ValueError('Panel control point or joint feedback does not match local FK: '+side)
    def solve(side, target):
        result = arms[side].ik(target, qside[side], IKOptions(max_seed_change_rad=1.5,
            position_tolerance_m=.0002, orientation_tolerance_rad=.003, max_iterations=250))
        if not result.success:
            raise RuntimeError('Local X2 IK failed: '+result.reason)
        return result.q_rad
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    mapping = role_sides(cal.get('role_to_arm'))
    choices = select_grasps(observations, poses, solve, qside, output/'selection', role_to_arm=mapping)
    blockers = motion_blockers(cal, state)
    try:
        requests = local_requests(choices, cal, state)
    except (ValueError, KeyError) as error:
        blockers.append(str(error))
        requests = []
    result = dict(choices=choices, role_to_arm=mapping, preview_requests=requests, blockers=blockers,
        local_target_checks_passed=not blockers, robot_commands_sent=0,
        observations=str(Path(observations).resolve()),
        source_sha256={str(Path(p).resolve()):digest(p) for p in (registration_file, calibration_file, panel_file)},
        limitations=['No hardware execution in this CLI', 'IK checks endpoints, not collision-free paths',
                     'Long approach requires a robot-aware planner; no automatic rebase',
                     'Closure/hold require fresh real visual evidence; no contact truth or assumed rigid attachment'])
    write(output/'grasp_plan.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('observations', 'registration', 'calibration', 'panel-state', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    a = parser.parse_args()
    result = plan(a.observations, a.registration, a.calibration, a.panel_state, a.output)
    print(json.dumps(dict(output=str(a.output), blockers=result['blockers'], robot_commands_sent=0), ensure_ascii=False))


if __name__ == '__main__':
    main()
