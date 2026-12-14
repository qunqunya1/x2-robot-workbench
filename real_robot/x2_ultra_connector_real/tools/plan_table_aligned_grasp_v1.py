"""Preserve Panda's top-grasp geometry in an observed TABLE-aligned frame.

Planning only. 145mm tool offset is user-confirmed for this trial, not a measured
calibration. No robot transport or publisher is present.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from x2_kinematics.core import ArmKinematics,IKOptions
from x2_kinematics.model_config import selected_urdf
from x2_kinematics.real_grasp import select_grasps,write


def plan(prepared,capture,output,tilt_deg=0,ik_hint_file=None):
    prepared,capture,output=Path(prepared),Path(capture),Path(output)
    output.mkdir(parents=True,exist_ok=False)
    trials=json.loads((prepared/'registration_trials.json').read_text(encoding='utf8'))
    roles=('plug','socket');valid=[t for t in trials if t['success']]
    if not valid:raise RuntimeError('No accepted original registration')
    chosen=min(valid,key=lambda t:sum(t['record']['results'][r]['selected_geometry_mm'] for r in roles))
    poses={r:np.array(chosen['poses'][r]) for r in roles}
    plane=json.loads((prepared/'support_plane.json').read_text(encoding='utf8'))
    n=np.array(plane['normal_torso']);n/=np.linalg.norm(n)
    x=np.array([1.,0,0])-n*n[0];x/=np.linalg.norm(x);y=np.cross(n,x)
    table=np.eye(4);table[:3,:3]=np.column_stack([x,y,n]);table[:3,3]=-plane['offset_m']*n
    table_from_torso=np.linalg.inv(table)
    aligned=output/'table_observations';aligned.mkdir()
    for role in roles:
        with np.load(prepared/'observations'/(role+'_observations.npz')) as z:data={k:z[k] for k in z.files}
        data['xyz']=(data['xyz']-table[:3,3])@table[:3,:3]
        data['normals']=data['normals']@table[:3,:3]
        np.savez_compressed(aligned/(role+'_observations.npz'),**data)
    meta=json.loads((capture/'metadata.json').read_text(encoding='utf8'))
    qlookup={j['name']:j['position'] for j in meta['joint_states']['arm']['joints']}
    mount=json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf8'))
    tools={};arms={};qside={}
    for side in ('left','right'):
        offset=np.eye(4);offset[2,3]=.145
        tools[side]=np.array(mount['wrist_from_sensor'][side])@offset
        arms[side]=ArmKinematics(selected_urdf(),side,tip_from_tcp=tools[side])
        qside[side]=np.array([qlookup[name] for name in arms[side].joint_names])
    rng=np.random.default_rng(310)
    ik_log=[]
    hints=json.loads(Path(ik_hint_file).read_text()).get('ik_log',[]) if ik_hint_file else []
    def solve(side,T):
        arm=arms[side];target=table@T
        ranked=sorted([row for row in hints if row['side']==side and row['success']],key=lambda row:np.linalg.norm(np.array(row['target_torso'])[:3,3]-target[:3,3])+.1*Rotation.from_matrix(np.array(row['target_torso'])[:3,:3]@target[:3,:3].T).magnitude())
        starts=[np.array(row['q']) for row in ranked[:2]]+[qside[side]]+[rng.uniform(arm.lower+.01,arm.upper-.01) for _ in range(10)]
        options=IKOptions(max_seed_change_rad=6.,max_iterations=300,position_tolerance_m=.0005,orientation_tolerance_rad=.003,joint_margin_rad=.01)
        best=None
        for index,start in enumerate(starts):
            result=arm.ik(target,start,options)
            if best is None or result.position_error_m+.15*result.orientation_error_rad<best.position_error_m+.15*best.orientation_error_rad:best=result
            if result.success:
                ik_log.append(dict(side=side,success=True,start=index,target_torso=target,q=result.q_rad));return result.q_rad
        ik_log.append(dict(side=side,success=False,target_torso=target,best_position_error_mm=best.position_error_m*1000,best_angle_error_deg=np.degrees(best.orientation_error_rad)))
        raise RuntimeError('No IK found for observed table-normal grasp: '+side)
    mapping=json.loads((prepared/'result.json').read_text())['role_to_arm']
    result=dict(T_torso_table=table,role_to_arm=mapping,approach_tilt_deg=tilt_deg,
        tcp_offset_m=.145,tcp_source='User accepted 145mm for this trial; not measured calibration',
        reference_source='Existing simulated depth observed standard; not real fixture reference',hardware_motion_commands_sent=0)
    try:
        choices=select_grasps(aligned,{r:table_from_torso@poses[r] for r in roles},solve,qside,output/'selection',role_to_arm=result['role_to_arm'],approach_tilt_deg=tilt_deg)
        result['choices_table']=choices
        result['choices_torso']={r:dict(choices[r],T=(table@np.array(choices[r]['T'])).tolist()) for r in roles}
        result['success']=True
    except Exception as error:result.update(success=False,error=repr(error))
    result['ik_log']=ik_log;write(output/'result.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('prepared','capture','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();r=plan(a.prepared,a.capture,a.output);print(json.dumps({k:v for k,v in r.items() if k!='ik_log'},default=lambda x:x.tolist()))
