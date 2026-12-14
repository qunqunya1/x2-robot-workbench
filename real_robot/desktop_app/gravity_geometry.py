"""Preflight the no-gripper X2 shoulder path using the local collision model."""

import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import mujoco
import numpy as np


X2 = Path(__file__).resolve().parent.parent / 'x2_ultra_connector_real'
sys.path.insert(0, str(X2))

from x2_kinematics.simulate import build_scene


TARGET_DEG = (-47.83, -39.83, -31.83, -23.83, -15.83, -7.83)
SWEEP_MARGIN_DEG = 2.
SHOULDER_HOUSING = ('left_shoulder_roll_link', 'torso_link')


def preflight(state):
    source = X2 / 'models/x2_ultra_simple_collision.urdf'
    joint_names = state['joint_names']
    start = np.asarray(state['q_rad'])
    lower, upper = (np.asarray(state[key]) for key in ('lower_rad', 'upper_rad'))
    shoulder_deg = float(np.rad2deg(start[0]))
    low = min(shoulder_deg, TARGET_DEG[0]) - SWEEP_MARGIN_DEG
    high = max(shoulder_deg, TARGET_DEG[-1]) + SWEEP_MARGIN_DEG
    if low < -66 or high > 10:
        raise ValueError('当前肩俯仰超出本次空腕测试的进场范围。')
    with TemporaryDirectory(prefix='x2_gravity_preflight_') as folder:
        model, _, _ = build_scene(Path(folder), source)
    # Use MuJoCo's alternate solver for this mesh pair. The native solver can
    # return a zero distance on the imported torso mesh without a contact.
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)
    data = mujoco.MjData(model)
    indices = [model.joint(name).qposadr[0] for name in joint_names]
    body = [model.body(int(i)).name for i in model.geom_bodyid]
    moving = {i for i, name in enumerate(body) if name.startswith('left_') and
              any(part in name for part in ('shoulder', 'elbow', 'wrist', 'flange'))}
    policy = X2 / 'models/x2_ultra_omnipicker/collision_policy.json'
    exclusions = {tuple(sorted((row['body1'], row['body2']))) for row in
                  json.loads(policy.read_text(encoding='utf-8'))['excluded_pairs']}

    def relevant(first, second):
        return (first in moving or second in moving) and tuple(sorted((body[first], body[second]))) not in exclusions

    floor = model.geom('floor').id
    collision = [i for i in range(model.ngeom) if model.geom_contype[i] > 0 and i != floor]
    pairs = []
    for i, first in enumerate(collision):
        for second in collision[i + 1:]:
            if not relevant(first, second):
                continue
            a, b = (int(model.geom_bodyid[g]) for g in (first, second))
            if a == b or model.body_parentid[a] == b or model.body_parentid[b] == a or model.body_weldid[a] == model.body_weldid[b]:
                continue
            is_housing = tuple(sorted((body[first], body[second]))) == SHOULDER_HOUSING
            pairs.append((first, second, is_housing))
    if {p[2] for p in pairs} != {False, True}:
        raise ValueError('空腕碰撞模型缺少手臂或肩部外壳几何。')

    minimum = np.full(3, np.inf)
    angles = np.linspace(low, high, int(np.ceil((high - low) / .25)) + 1)
    for angle in angles:
        q = start.copy()
        q[0] = np.deg2rad(angle)
        margin = float(np.min(np.minimum(q - lower, upper - q)))
        data.qpos[indices] = q
        mujoco.mj_forward(model, data)
        if margin < np.deg2rad(8.) or any(relevant(c.geom1, c.geom2) for c in data.contact):
            raise ValueError(f'路径预检在 {angle:.2f}° 检测到碰撞或关节限位余量不足。')
        for first, second, housing in pairs:
            distance = float(mujoco.mj_geomDistance(model, data, first, second, .06, None))
            if distance < (.005 if housing else .012):
                raise ValueError(f'路径预检在 {angle:.2f}° 的 {body[first]} / {body[second]} 间隙不足。')
            minimum[int(housing)] = min(minimum[int(housing)], distance)
        minimum[2] = min(minimum[2], margin)
    return dict(instance=state['instance_id'], joint_names=joint_names, start_q_rad=start.tolist(),
                waist_rad=state['waist_feedback']['q_rad'], target_deg=list(TARGET_DEG),
                corridor_deg=[low, high], sample_count=len(angles), collision_urdf_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                min_other_clearance_mm=float(minimum[0] * 1000), min_shoulder_clearance_mm=float(minimum[1] * 1000),
                min_joint_margin_deg=float(np.rad2deg(minimum[2])))
