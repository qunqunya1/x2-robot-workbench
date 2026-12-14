"""Offline full-body sweep from measured joints to waist/leg zero. No ROS."""
import json
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from x2_kinematics.model_config import selected_urdf


def check(output,body_state=None,arm_state=None):
    output=Path(output);output.mkdir(exist_ok=False)
    report=ROOT/'reports/body_zero_20261102_v1'
    source=selected_urdf(collision=True);urdf=ET.parse(source).getroot();assets={}
    compiler=urdf.find('mujoco/compiler');compiler.set('fusestatic','false');compiler.set('balanceinertia','true');compiler.set('meshdir','meshes')
    for mesh in urdf.findall('.//mesh'):
        path=(source.parent/mesh.get('filename')).resolve();assets[path.name]=path.read_bytes();mesh.set('filename',path.name)
    model=mujoco.MjModel.from_xml_string(ET.tostring(urdf,encoding='unicode'),assets)
    with tempfile.TemporaryDirectory(prefix='x2_body_') as temp:
        path=Path(temp)/'model.xml';mujoco.mj_saveLastXML(str(path),model);root=ET.fromstring(path.read_text())
    for joint in urdf.findall('joint'):
        body=root.find(".//body[@name='"+joint.find('child').get('link')+"']");origin=joint.find('origin')
        if body is None:continue
        body.set('pos',origin.get('xyz','0 0 0') if origin is not None else '0 0 0')
        rpy=np.fromstring(origin.get('rpy','0 0 0') if origin is not None else '0 0 0',sep=' ')
        body.set('quat',' '.join(map(str,Rotation.from_euler('xyz',rpy).as_quat()[[3,0,1,2]])))
    policy=json.loads((source.parent/'collision_policy.json').read_text());contact=root.find('contact')
    if contact is None:contact=ET.SubElement(root,'contact')
    for pair in policy['excluded_pairs']:ET.SubElement(contact,'exclude',body1=pair['body1'],body2=pair['body2'])
    pre=json.loads((report/'preflight.json').read_text());panel=json.loads((report/'arm_panel_before.json').read_text(encoding='utf-8-sig'))
    q={j['name']:j['q'] for group in pre['feedback'].values() for j in group['joints']}
    q.update(zip(panel['joint_names'],panel['q_rad']))
    meta=json.loads((ROOT/'reports/direct_grasp_20261102_v1/onboard/capture_stable/metadata.json').read_text())
    q.update({j['name']:j['position'] for j in meta['joint_states']['head']['joints']})
    def load():return mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),assets)
    model=load();data=mujoco.MjData(model)
    def assign(model,data,values):
        for name,value in values.items():data.qpos[model.jnt_qposadr[model.joint(name).id]]=value
        mujoco.mj_forward(model,data)
    assign(model,data,q);torso=model.body('torso_link').id;T=np.eye(4);T[:3,:3]=data.xmat[torso].reshape(3,3);T[:3,3]=data.xpos[torso]
    plane=json.loads((ROOT/'reports/direct_grasp_20261102_v1/table_grasp_margin_v2/result.json').read_text());table=T@np.array(plane['T_torso_table'])
    # The table stays fixed in the original pelvis frame. Refresh joint poses
    # only after anchoring the observed plane at the original waist angles.
    if body_state:
        state=json.loads(Path(body_state).read_text())
        for group,names in ((g,[j['name'] for j in pre['feedback'][g]['joints']]) for g in pre['feedback']):
            q.update({n:state['feedback'][group][i][0] for i,n in enumerate(names)})
    if arm_state:
        latest=json.loads(Path(arm_state).read_text(encoding='utf-8-sig'));q.update(zip(latest['joint_names'],latest['q_rad']))
    center=table@np.array([.34,0,-.025,1.]);world=root.find('worldbody')
    ET.SubElement(world,'geom',name='observed_table',type='box',pos=' '.join(map(str,center[:3])),size='.22 .24 .025',quat=' '.join(map(str,Rotation.from_matrix(table[:3,:3]).as_quat()[[3,0,1,2]])))
    model=load();model.geom_margin[:]=np.maximum(model.geom_margin,.006);data=mujoco.MjData(model)
    lower_names=[j['name'] for group in pre['feedback'].values() for j in group['joints']]
    rows=[]
    for fraction in np.linspace(0,1,241):
        values=dict(q);values.update({name:q[name]*(1-fraction) for name in lower_names});assign(model,data,values)
        collisions=[]
        for c in data.contact:
            # The native pelvis/hip assembly has a measured model gap around
            # 2.6mm even at neutral. Keep all geometry: require 1mm self gap
            # and 4mm clearance from the observed table.
            table_contact=any(model.geom(int(g)).name=='observed_table' for g in (c.geom1,c.geom2))
            if c.dist<(.004 if table_contact else .001):
                collisions.append(dict(bodies=[model.body(int(model.geom_bodyid[g])).name for g in (c.geom1,c.geom2)],distance_mm=float(c.dist*1000)))
        rows.append(dict(fraction=float(fraction),collisions=collisions))
    result=dict(success=not any(row['collisions'] for row in rows),samples=len(rows),rows=rows,initial_q=q,
        moving_joints=lower_names,self_clearance_m=.001,table_clearance_m=.004,source_urdf=str(source),exclusions=policy['excluded_pairs'],
        support_assumption='User confirmed suspended load support and full leg extension clearance',robot_commands_sent=0)
    (output/'result.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps(dict(success=result['success'],first_collisions=next((r for r in rows if r['collisions']),None))))
    return result


if __name__=='__main__':check(Path(sys.argv[1]),sys.argv[2] if len(sys.argv)>2 else None,sys.argv[3] if len(sys.argv)>3 else None)
