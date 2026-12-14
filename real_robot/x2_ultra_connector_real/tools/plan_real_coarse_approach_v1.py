"""Call original Panda v190 joint/RRT planner against actual encoder/table model.

Hardware adaptation: 4mm contact clearance and <=.01rad edge samples; include
torso/leg robot geometry in the original arm contact classifier. No execution.
"""
import argparse,ast,json
from pathlib import Path
import sys,xml.etree.ElementTree as ET
import mujoco,numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from x2_kinematics.core import ArmKinematics,IKOptions
from x2_kinematics.model_config import selected_urdf
from x2_kinematics.real_grasp import write,digest


def plan(capture,collision,role,output,joint_feedback=None):
    capture,collision,output=Path(capture),Path(collision),Path(output)
    output.mkdir(parents=True,exist_ok=False)
    metadata=json.loads((capture/'metadata.json').read_text(encoding='utf8'))
    qmap={j['name']:j['position'] for j in metadata['joint_states']['arm']['joints']}
    if joint_feedback is not None:
        feedback=json.loads(Path(joint_feedback).read_text(encoding='utf-8-sig'))
        if feedback.get('fault') or feedback.get('control_owner') is not None or not feedback.get('can_arm'):
            raise ValueError('Current robot feedback is not ready for planning')
        captured_waist=np.array([j['position'] for j in metadata['joint_states']['waist']['joints']])
        if np.max(np.abs(captured_waist-feedback['waist_feedback']['q_rad']))>.002:
            raise ValueError('Waist changed since scene capture; rebuild the collision model')
        qmap.update(zip(feedback['joint_names'],feedback['q_rad']))
    data=json.loads((collision/'result.json').read_text(encoding='utf8'));part=data['roles'][role];side=part['side'];target=np.array(part['stages']['pregrasp']['target_torso'])
    assets={}
    for mesh in ET.parse(collision/'encoder_configuration.urdf').getroot().findall('.//mesh'):
        p=Path(mesh.get('filename'));assets[p.name]=p.read_bytes()
    m=mujoco.MjModel.from_xml_string((collision/'scene.xml').read_text(encoding='utf8'),assets);d=mujoco.MjData(m)
    mount=json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf8'));offset=np.eye(4);offset[2,3]=.145
    arms={s:ArmKinematics(selected_urdf(),s,tip_from_tcp=np.array(mount['wrist_from_sensor'][s])@offset) for s in ('left','right')}
    for a in arms.values():
        for name in a.joint_names:d.qpos[m.jnt_qposadr[m.joint(name).id]]=qmap[name]
    mujoco.mj_forward(m,d)
    arm='master' if role=='plug' else 'slave';mapping={'master':data['roles']['plug']['side'],'slave':data['roles']['socket']['side']}
    class Sim:
        model=m;data=d
        def _joint_names(self,a):return arms[mapping[a]].joint_names
        def joint_qpos_id(self,name):return int(m.jnt_qposadr[m.joint(name).id])
        def get_joint_positions(self,a):return d.qpos[[self.joint_qpos_id(n) for n in self._joint_names(a)]].copy()
    class Environment:
        sim=Sim();geometry_ids={};table_id=m.geom('real_observed_table').id;arm_geoms={}
        def solve(self,a,T):
            s=mapping[a];solver=arms[s];seed=self.sim.get_joint_positions(a)
            result=solver.ik(T,seed,IKOptions(max_seed_change_rad=6.,max_iterations=300,position_tolerance_m=.0005,orientation_tolerance_rad=.003,joint_margin_rad=.01))
            if result.success:return result.q_rad
            for known in part['stages']['pregrasp']['trials']:
                q=np.array(known['q'])
                if not known['contacts'] and np.all(q>=solver.lower+.01) and np.all(q<=solver.upper-.01):return q
            raise RuntimeError('No known reachable pregrasp')
    e=Environment()
    for g in range(m.ngeom):
        body=m.body(int(m.geom_bodyid[g])).name or ''
        body_side='right' if body.startswith(('right_','R_')) else 'left' if body.startswith(('left_','L_')) else None
        e.arm_geoms[g]=(next(a for a,s in mapping.items() if s==body_side) if body_side else 'static_robot') if int(m.geom_bodyid[g])!=0 else None
    source=ROOT.parent/'dual_arm_peg_in_hole/experiments/cross_embodiment_eval_20261025/tabletop_grasp_v190.py'
    text=source.read_text(encoding='utf8');node=next(n for n in ast.parse(text).body if isinstance(n,ast.FunctionDef) and n.name=='joint_plan_move');raw=ast.get_source_segment(text,node)
    adapted=raw.replace('c.dist>=.0005','c.dist>=.004').replace('/.055','/.01').replace('np.maximum(m.geom_margin[robotids],.001)','np.maximum(m.geom_margin[robotids],.006)')
    adapted=adapted.replace('        # Candidate IK solutions','        if not valid(start):raise RuntimeError("Initial robot pose violates 4mm planning clearance")\n        # Candidate IK solutions')
    ns=dict(mujoco=mujoco,np=np,Rotation=Rotation,Path=Path,write=write)
    exec(compile(adapted,str(source),'exec'),ns)
    result=dict(role=role,side=side,target_torso=target,initial_q14=np.array([qmap[n] for a in arms.values() for n in a.joint_names]),
        source_sha256=digest(source),adapted_definition=adapted,hardware_motion_commands_sent=0,
        joint_feedback_file=str(joint_feedback) if joint_feedback is not None else None)
    try:
        planned=ns['joint_plan_move'](e,arm,target,output/'joint_plan.json',1031,execute=False)
        result.update(success=True,path=planned['path'],collision_queries=planned['collision_queries'],
            joint_names=list(arms[side].joint_names),planning_clearance_m=.004,edge_sample_max_rad=.01)
    except Exception as error:
        result.update(success=False,error=repr(error))
    write(output/'result.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('capture','collision','output'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--role',choices=('plug','socket'),default='plug')
    a=p.parse_args();r=plan(a.capture,a.collision,a.role,a.output);print(json.dumps({k:v for k,v in r.items() if k not in ('adapted_definition','path')},default=lambda v:v.tolist()))
