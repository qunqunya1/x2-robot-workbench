"""Encoder/observed-table collision model for the actual grasp trial. No motion.

Model FK is cross-checked against original torso-frame FK. Robot/self/table
collision shapes remain enabled; only the existing vendor wrist policy applies.
"""
import argparse
import ast
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from x2_kinematics.simulate import build_scene
from x2_kinematics.core import ArmKinematics,IKOptions
from x2_kinematics.model_config import selected_urdf
from x2_kinematics.real_grasp import write,digest


def matrix(position,rotation):
    T=np.eye(4);T[:3,3]=position;T[:3,:3]=rotation;return T


def build(capture,table_plan,output,pregrasp_height=.04):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    meta=json.loads((Path(capture)/'metadata.json').read_text(encoding='utf8'))
    qlookup={j['name']:j['position'] for v in meta['joint_states'].values() for j in v['joints']}
    source=selected_urdf(collision=True);urdf=ET.parse(source).getroot()
    for mesh in urdf.findall('.//mesh'):mesh.set('filename',str((source.parent/mesh.get('filename')).resolve()))
    for joint in urdf.findall('joint'):
        name=joint.get('name')
        if name in qlookup and not name.startswith(('left_','right_')) and joint.get('type')=='revolute':
            origin=joint.find('origin');base=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' '))
            axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ')
            origin.set('rpy',' '.join(map(str,(base*Rotation.from_rotvec(axis*qlookup[name])).as_euler('xyz'))))
    adjusted=output/'encoder_configuration.urdf';ET.ElementTree(urdf).write(adjusted,encoding='unicode')
    (output/'collision_policy.json').write_bytes((source.parent/'collision_policy.json').read_bytes())
    base_folder=output/'import';base_folder.mkdir();m,_,_=build_scene(base_folder,adjusted)
    root=ET.parse(base_folder/'scene.xml').getroot();world=root.find('worldbody')
    d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    torso=m.body('torso_link').id;correction=np.linalg.inv(matrix(d.xpos[torso],d.xmat[torso].reshape(3,3)))
    for body in world.findall('body'):
        name=body.get('name');index=m.body(name).id
        T=correction@matrix(d.xpos[index],d.xmat[index].reshape(3,3))
        body.set('pos',' '.join(map(str,T[:3,3])));body.set('quat',' '.join(map(str,Rotation.from_matrix(T[:3,:3]).as_quat()[[3,0,1,2]])))
    plan=json.loads(Path(table_plan).read_text(encoding='utf8'));table=np.array(plan['T_torso_table']);R=table[:3,:3]
    # Table bounds from the visible paper and surrounding observed tabletop.
    center=table@np.array([.34,0,-.025,1.])
    ET.SubElement(world,'geom',name='real_observed_table',type='box',pos=' '.join(map(str,center[:3])),
        quat=' '.join(map(str,Rotation.from_matrix(R).as_quat()[[3,0,1,2]])),size='.22 .24 .025',rgba='.5 .5 .5 1',contype='1',conaffinity='1')
    assets={}
    for mesh in urdf.findall('.//mesh'):
        path=Path(mesh.get('filename'));assets[path.name]=path.read_bytes()
    xml=ET.tostring(root,encoding='unicode');(output/'scene.xml').write_text(xml,encoding='utf8')
    m=mujoco.MjModel.from_xml_string(xml,assets);d=mujoco.MjData(m)
    arms={};tools={};qs={};mount=json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf8'))
    for side in ('left','right'):
        offset=np.eye(4);offset[2,3]=.145;tools[side]=np.array(mount['wrist_from_sensor'][side])@offset
        arms[side]=ArmKinematics(selected_urdf(),side,tip_from_tcp=tools[side]);qs[side]=np.array([qlookup[n] for n in arms[side].joint_names])
        for name,q in zip(arms[side].joint_names,qs[side]):d.qpos[m.jnt_qposadr[m.joint(name).id]]=q
    mujoco.mj_forward(m,d)
    for side in arms:
        bid=m.body(side+'_wrist_roll_link').id;fk=matrix(d.xpos[bid],d.xmat[bid].reshape(3,3))@tools[side]
        assert np.max(np.abs(fk-arms[side].fk(qs[side])))<1e-6,'Encoder model frame mismatch'
    def contacts():
        rows=[]
        for c in d.contact:
            if c.dist>=.001:continue
            names=[m.body(int(m.geom_bodyid[g])).name for g in (c.geom1,c.geom2)]
            # Report all meaningful robot/table/self contacts, including model
            # overlaps. No new pair exclusions are silently introduced.
            rows.append(dict(body=names,geom=[m.geom(int(g)).name for g in (c.geom1,c.geom2)],distance_mm=float(c.dist*1000)))
        return rows
    initial=contacts();result=dict(initial_contacts=initial,roles={},hardware_motion_commands_sent=0,
        collision_source_sha256=digest(source),table_provenance='Observed paper plane, conservative tabletop bounds',
        gripper_geometry='Vendor nominal closed fingers; open-envelope validation still required',model_fk_crosscheck_passed=True)
    rng=np.random.default_rng(1031)
    for role,side in plan['role_to_arm'].items():
        goal=np.array(plan['choices_torso'][role]['T']);points={}
        for stage,height in (('pregrasp',pregrasp_height),('grasp',0.)):
            target=goal.copy();target[:3,3]+=table[:3,2]*height
            trials=[]
            hints=sorted([row for row in plan.get('ik_log',[]) if row['side']==side and row['success']],key=lambda row:np.linalg.norm(np.array(row['target_torso'])[:3,3]-target[:3,3])+.1*Rotation.from_matrix(np.array(row['target_torso'])[:3,:3]@target[:3,:3].T).magnitude())
            starts=[np.array(row['q']) for row in hints[:2]]+[qs[side]]+[rng.uniform(arms[side].lower+.01,arms[side].upper-.01) for _ in range(15)]
            for seed in starts:
                ik=arms[side].ik(target,seed,IKOptions(max_seed_change_rad=6.,max_iterations=300,position_tolerance_m=.0005,orientation_tolerance_rad=.003,joint_margin_rad=.01))
                if not ik.success:continue
                for s in arms:
                    for name,q in zip(arms[s].joint_names,ik.q_rad if s==side else qs[s]):d.qpos[m.jnt_qposadr[m.joint(name).id]]=q
                mujoco.mj_forward(m,d);collision=contacts()
                trials.append(dict(q=ik.q_rad,contacts=collision,cost=float(np.linalg.norm(ik.q_rad-qs[side]))))
                if not collision:break
            points[stage]=dict(target_torso=target,trials=trials,clear=any(not t['contacts'] for t in trials))
            print('COLLISION_CHECK',role,stage,len(trials),points[stage]['clear'],flush=True)
        result['roles'][role]=dict(side=side,stages=points)
    write(output/'result.json',result);return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True);p.add_argument('--table-plan',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--pregrasp-height',type=float,default=.04)
    a=p.parse_args();r=build(a.capture,a.table_plan,a.output,a.pregrasp_height);print(json.dumps(dict(initial_contacts=r['initial_contacts'],stages={role:{s:v['clear'] for s,v in row['stages'].items()} for role,row in r['roles'].items()})))
