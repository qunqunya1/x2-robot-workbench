"""Current-boot whole-body zero sweep against native self geometry and real floor."""
import argparse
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
from x2_kinematics.real_grasp import object_cloud
from analyze_real_grasp_frame import urdf_transform


def check(report,output):
    report,output=Path(report),Path(output);output.mkdir(exist_ok=False)
    pre=json.loads((report/'onboard/preflight.json').read_text());capture=report/'onboard/capture_before'
    meta=json.loads((capture/'metadata.json').read_text());q={j['name']:j['q'] for g in pre['feedback'].values() for j in g['joints']}
    for g in ('head','waist','arm'):
        for j in meta['joint_states'][g]['joints']:
            if abs(q[j['name']]-j['position'])>.003:raise ValueError('Robot moved during scene capture')
            q[j['name']]=j['position']
    factory=json.loads((ROOT/'reports/real_grasp_onboard_20261031_v1/onboard/camera_probe_002.json').read_text())
    rgb_frame,depth_frame=meta['rgb']['frame_id'],meta['depth']['frame_id']
    tf=factory['transforms'][rgb_frame+' -> '+depth_frame];T_rgb_depth=np.eye(4)
    T_rgb_depth[:3,:3]=Rotation.from_quat(tf['quaternion_xyzw']).as_matrix();T_rgb_depth[:3,3]=tf['xyz_m']
    T_torso_rgb=urdf_transform(selected_urdf(),q,'torso_link',rgb_frame)
    cal=dict(coordinate_frame='torso_link',rgb_optical_frame=rgb_frame,depth_optical_frame=depth_frame,
        head_configuration_verified=True,rgb_depth_extrinsic_verified=True,
        T_torso_depth_optical=T_torso_rgb@T_rgb_depth,T_rgb_optical_depth_optical=T_rgb_depth,
        workspace_bounds_torso_m=[[-3,-3,-3],[3,3,3]],depth_range_m=[.15,3.])
    with np.load(capture/'rgbd.npz') as z:rgb,depth=z['rgb'],z['depth_m']
    points,_,_=object_cloud(rgb,depth,meta,cal,dict(polygon_xy=[[350,150],[1150,150],[1150,600],[350,600]]))
    rng=np.random.default_rng(1203);best=None
    for _ in range(400):
        s=points[rng.choice(len(points),3,False)];n=np.cross(s[1]-s[0],s[2]-s[0]);length=np.linalg.norm(n)
        if length<1e-9:continue
        n/=length
        inside=np.abs((points-s[0])@n)<.006
        if best is None or inside.sum()>best.sum():best=inside
    if best is None or best.mean()<.65:raise ValueError('No dominant observed floor plane')
    center=points[best].mean(0);_,_,v=np.linalg.svd(points[best]-center,full_matrices=False);normal=v[-1]
    if normal[2]<0:normal=-normal
    offset=-normal@center
    source=selected_urdf(collision=True);urdf=ET.parse(source).getroot();assets={}
    compiler=urdf.find('mujoco/compiler');compiler.set('fusestatic','false');compiler.set('balanceinertia','true');compiler.set('meshdir','meshes')
    for mesh in urdf.findall('.//mesh'):
        path=(source.parent/mesh.get('filename')).resolve();assets[path.name]=path.read_bytes();mesh.set('filename',path.name)
    model=mujoco.MjModel.from_xml_string(ET.tostring(urdf,encoding='unicode'),assets)
    with tempfile.TemporaryDirectory(prefix='x2_bodyfresh_') as tmp:
        path=Path(tmp)/'model.xml';mujoco.mj_saveLastXML(str(path),model);root=ET.fromstring(path.read_text())
    for joint in urdf.findall('joint'):
        body=root.find(".//body[@name='"+joint.find('child').get('link')+"']");origin=joint.find('origin')
        if body is None:continue
        body.set('pos',origin.get('xyz','0 0 0') if origin is not None else '0 0 0')
        rpy=np.fromstring(origin.get('rpy','0 0 0') if origin is not None else '0 0 0',sep=' ')
        body.set('quat',' '.join(map(str,Rotation.from_euler('xyz',rpy).as_quat()[[3,0,1,2]])))
    policy=json.loads((source.parent/'collision_policy.json').read_text());contact=root.find('contact')
    if contact is None:contact=ET.SubElement(root,'contact')
    for pair in policy['excluded_pairs']:ET.SubElement(contact,'exclude',body1=pair['body1'],body2=pair['body2'])
    def load():return mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),assets)
    def assign(model,data,values):
        for name,value in values.items():data.qpos[model.jnt_qposadr[model.joint(name).id]]=value
        mujoco.mj_forward(model,data)
    model=load();data=mujoco.MjData(model);assign(model,data,q);torso=model.body('torso_link').id
    R=data.xmat[torso].reshape(3,3);translation=data.xpos[torso];n=R@normal;d=offset-n@translation
    z=n;x=np.array([1.,0,0])-z*z[0];x/=np.linalg.norm(x);y=np.cross(z,x)
    ET.SubElement(root.find('worldbody'),'geom',name='observed_floor',type='plane',pos=' '.join(map(str,-d*n)),size='3 3 .01',quat=' '.join(map(str,Rotation.from_matrix(np.column_stack([x,y,z])).as_quat()[[3,0,1,2]])))
    model=load();model.geom_margin[:]=np.maximum(model.geom_margin,.006);data=mujoco.MjData(model)
    moving=[j['name'] for g in ('leg','waist') for j in pre['feedback'][g]['joints']];rows=[]
    for fraction in np.linspace(0,1,241):
        values=dict(q);values.update({name:q[name]*(1-fraction) for name in moving});assign(model,data,values);collisions=[]
        for c in data.contact:
            floor=any(model.geom(int(g)).name=='observed_floor' for g in (c.geom1,c.geom2))
            if c.dist<(.005 if floor else .001):collisions.append(dict(bodies=[model.body(int(model.geom_bodyid[g])).name for g in (c.geom1,c.geom2)],distance_mm=float(c.dist*1000)))
        rows.append(dict(fraction=float(fraction),collisions=collisions))
    result=dict(success=not any(r['collisions'] for r in rows),initial_q=q,moving_joints=moving,rows=rows,
        floor_plane_torso=dict(normal=normal.tolist(),offset_m=float(offset),inliers=float(best.mean())),
        floor_plane_base=dict(normal=n.tolist(),offset_m=float(d)),self_clearance_m=.001,floor_clearance_m=.005,
        camera_extrinsic='Factory RGB-D TF plus nominal URDF/head encoders; unmeasured hand-eye',
        scope='Current boot; no table visible in captured scene; user-confirmed suspended support and free leg extension',robot_commands_sent=0)
    (output/'result.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps(dict(success=result['success'],floor=result['floor_plane_base'],first_collision=next((r for r in rows if r['collisions']),None))))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--report',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();check(a.report,a.output)
