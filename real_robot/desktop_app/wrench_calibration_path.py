"""Preflight the eight small joint moves against the robot collision model in memory."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from x2_kinematics.aimdk_bridge.body_zero_hold_v3 import LEG_NAMES
from x2_kinematics.aimdk_bridge.protocol import ARM_NAMES, WAIST_NAMES
from x2_kinematics.aimdk_bridge.wrench_calibration import vector


def check_path(state, points):
    project = Path(__file__).resolve().parent.parent / 'x2_ultra_connector_real'
    urdf = project / 'models/x2_ultra_omnipicker/x2_ultra_omnipicker_simple_collision.urdf'
    robot = ET.parse(urdf).getroot()
    robot.find('mujoco/compiler').attrib.update(
        meshdir='', discardvisual='true', fusestatic='false', balanceinertia='true')
    assets = {}
    for mesh in robot.findall('.//mesh'):
        path = (urdf.parent / mesh.attrib['filename']).resolve()
        if path.name not in assets:
            assets[path.name] = path.read_bytes()
        mesh.set('filename', path.name)
    model = mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding='unicode'), assets)
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)
    data = mujoco.MjData(model)
    body_ids = model.geom_bodyid
    names = [model.body(int(i)).name for i in body_ids]
    policy = json.loads(urdf.with_name('collision_policy.json').read_text(encoding='utf-8'))
    excluded = {frozenset((row['body1'], row['body2'])) for row in policy['excluded_pairs']}
    parent = model.body_parentid
    moving = {i for i, name in enumerate(names) if name.startswith(('left_', 'right_')) and
              any(part in name for part in ('shoulder', 'elbow', 'wrist', 'picker', 'claw', 'flange'))}
    pairs = []
    for a in range(model.ngeom):
        for b in range(a + 1, model.ngeom):
            ia, ib = body_ids[a], body_ids[b]
            pair = frozenset((names[a], names[b]))
            if (a not in moving and b not in moving or ia == ib or parent[ia] == ib or parent[ib] == ia or
                    model.body_weldid[ia] == model.body_weldid[ib] or pair in excluded):
                continue
            housing = 'torso_link' in pair and any(name.endswith('_shoulder_roll_link') for name in pair)
            pairs.append((a, b, .005 if housing else .015))
    waist = vector(state['waist_feedback']['q_rad'], 3)
    legs = vector(state['body_zero']['q_rad']['leg'], len(LEG_NAMES))
    for name, angle in zip((*WAIST_NAMES, *LEG_NAMES), np.r_[waist, legs]):
        data.qpos[model.joint(name).qposadr[0]] = angle
    arm_indices = [model.joint(name).qposadr[0] for name in ARM_NAMES]
    for index, (start, end) in enumerate(zip(points, points[1:]), 1):
        steps = max(1, int(np.ceil(np.max(np.abs(start - end)) / .012)))
        for q in np.linspace(start, end, steps + 1):
            data.qpos[arm_indices] = q
            mujoco.mj_forward(model, data)
            for a, b, clearance in pairs:
                if mujoco.mj_geomDistance(model, data, a, b, .018, None) < clearance:
                    raise ValueError(f'第 {index} 段自碰撞余量不足（{names[a]} / {names[b]}）')
