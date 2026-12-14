"""Prepare an actual observed grasp target; no hardware transport or publisher.

The existing X2 single-head observed simulation reference is only a provisional
registration reference, explicitly not a measured real fixture reference.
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
from x2_kinematics.real_grasp import object_cloud,normals,register,write,digest,select_grasps


def pca(points):
    _,axes=np.linalg.eigh(np.cov(points.T));axes=axes[:,::-1]
    if np.linalg.det(axes)<0:axes[:,-1]*=-1
    return axes


def prepare(scene,capture,output,paper_polygon=None,skip_nominal_ik=False):
    scene,capture,output=Path(scene),Path(capture),Path(output)
    output.mkdir(parents=True,exist_ok=False)
    cal=json.loads((scene/'nominal_calibration.json').read_text(encoding='utf8'))
    meta=json.loads((capture/'metadata.json').read_text(encoding='utf8'))
    with np.load(capture/'rgbd.npz') as z:rgb=z['rgb'];depth=z['depth_m']
    # Explicit paper ROI selected from this saved frame, used ONLY to fit its
    # observed support plane. It never substitutes a connector pose/mask.
    paper=dict(polygon_xy=paper_polygon or [[440,185],[890,185],[890,500],[440,500]])
    cloud,_,_=object_cloud(rgb,depth,meta,cal,paper)
    rng=np.random.default_rng(312);best=None
    for _ in range(300):
        q=cloud[rng.choice(len(cloud),3,False)];n=np.cross(q[1]-q[0],q[2]-q[0]);length=np.linalg.norm(n)
        if length<1e-8:continue
        n/=length;d=-n@q[0];inside=np.abs(cloud@n+d)<.0025
        if best is None or inside.sum()>best.sum():best=inside
    if best is None or best.mean()<.7:raise RuntimeError('No dominant observed support plane in paper ROI')
    center=cloud[best].mean(0);_,_,axes=np.linalg.svd(cloud[best]-center,full_matrices=False);n=axes[-1]
    if n[2]<0:n=-n
    d=-n@center
    write(output/'support_plane.json',dict(normal_torso=n,offset_m=d,roi_pixels=paper['polygon_xy'],inlier_fraction=float(best.mean()),provenance='Real paper depth RANSAC; nominal URDF camera-to-torso'))
    obs=output/'observations';obs.mkdir();roles=('plug','socket');cleaned={};removed={}
    for role in roles:
        with np.load(scene/'observations'/(role+'_observations.npz')) as z:data={k:z[k] for k in z.files}
        xyz=data['xyz'];height=xyz@n+d;keep=height>.003
        cleaned[role]=xyz[keep];removed[role]=dict(input=len(xyz),kept=int(keep.sum()),removed_support_points=int((~keep).sum()),height_quantiles_mm=np.quantile(height,[.01,.5,.99])*1000)
        if keep.sum()<80:raise RuntimeError('Too few actual object points after support rejection: '+role)
        data['xyz']=xyz[keep];data['normals']=normals(data['xyz'],data['camera_eye'][0]);np.savez_compressed(obs/(role+'_observations.npz'),**data)
    write(obs/'provenance.json',dict(calibration_sha256=digest(scene/'nominal_calibration.json'),source_observations=str(scene/'observations'),filter='Observed support-plane distance >3mm',removed=removed))
    ref=ROOT/'reports/panda_method_transfer_pilot_v6/head_standard_reference'
    with np.load(ref/'body_frame_observed_reference.npz') as z:references={r:z[r+'_xyz'] for r in roles}
    seeds={}
    signs=[(1,1,1),(1,-1,-1),(-1,1,-1),(-1,-1,1)]
    for role in roles:
        x=cleaned[role];target=references[role];a,b=pca(x),pca(target);possible=[]
        for sign in signs:
            R=a@np.diag(sign)@b.T;T=np.eye(4);T[:3,:3]=R;T[:3,3]=x.mean(0)-R@target.mean(0)
            # The stored reference sees the connector's body -Y surface from above.
            score=float((-R[:,1])@n);possible.append((score,T))
        possible.sort(key=lambda row:-row[0]);seeds[role]=[t for _,t in possible[:2]]
    trials=[]
    for index in range(2):
        prior=output/f'prior_{index}.json';write(prior,dict(T_torso_body={r:seeds[r][index] for r in roles},source='Observed-cloud PCA initialization only; no current true pose'))
        try:
            poses=register(obs,ref,prior,output/f'registered_{index}')
            record=json.loads((output/f'registered_{index}/registration.json').read_text(encoding='utf8'))
            trials.append(dict(index=index,success=True,poses=poses,record=record))
        except Exception as error:trials.append(dict(index=index,success=False,error=repr(error)))
    write(output/'registration_trials.json',trials)
    valid=[t for t in trials if t['success']]
    if not valid:
        write(output/'result.json',dict(success=False,stage='registration',trials=trials,hardware_motion_commands_sent=0))
        raise RuntimeError('Current real clouds did not pass original Panda registration quality gate')
    chosen=min(valid,key=lambda t:sum(t['record']['results'][r]['selected_geometry_mm'] for r in roles))
    poses=chosen['poses']
    mapping={r:'left' if np.median(cleaned[r][:,1])>0 else 'right' for r in roles}
    if len(set(mapping.values()))!=2:raise ValueError('Both observed objects on the same arm side; evaluate dual-arm assignment explicitly')
    if skip_nominal_ik:
        result=dict(success=True,stage='registration_only',T_torso_body=poses,role_to_arm=mapping,registration_index=chosen['index'],hardware_execution_allowed=False,hardware_motion_commands_sent=0)
        write(output/'result.json',result);return result
    mount=json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf8'))
    nominal_tcp=np.eye(4);nominal_tcp[2,3]=.145
    qmap={j['name']:j['position'] for j in meta['joint_states']['arm']['joints']}
    arms={s:ArmKinematics(selected_urdf(),s,tip_from_tcp=np.asarray(mount['wrist_from_sensor'][s])@nominal_tcp) for s in ('left','right')}
    qs={s:np.array([qmap[j] for j in arms[s].joint_names]) for s in arms}
    def solve(side,target):
        arm=arms[side];options=IKOptions(max_seed_change_rad=6.,max_iterations=160,position_tolerance_m=.0002,orientation_tolerance_rad=.003)
        starts=[qs[side]]+[rng.uniform(arm.lower+.01,arm.upper-.01) for _ in range(6)]
        for seed in starts:
            result=arm.ik(target,seed,options)
            if result.success:return result.q_rad
        raise RuntimeError('No valid nominal X2 IK for '+side)
    try:
        choices=select_grasps(obs,poses,solve,qs,output/'grasp_selection',role_to_arm=mapping)
        result=dict(success=True,nominal_grasp_choices=choices,T_torso_body=poses,role_to_arm=mapping,
            reference_provenance='X2 v6 simulated single-head observed standard, not a real fixture reference',
            tcp_provenance='145mm simulation assumption only; physical value NOT verified',
            hardware_execution_allowed=False,missing=['Measured or geometrically verified grasp TCP','Collision-checked coarse approach','Physical camera-to-robot validation'],
            registration_index=chosen['index'],hardware_motion_commands_sent=0)
    except Exception as error:result=dict(success=False,stage='nominal_grasp_IK',error=repr(error),T_torso_body=poses,role_to_arm=mapping,hardware_motion_commands_sent=0)
    write(output/'result.json',result);return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('scene','capture','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();print(json.dumps(prepare(a.scene,a.capture,a.output),default=lambda x:x.tolist()))
