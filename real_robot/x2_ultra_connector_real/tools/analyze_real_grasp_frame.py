"""Use synchronized real head encoders, factory RGB-D TF and observed masks.

URDF camera-to-torso is explicitly nominal. This tool generates no commands.
"""
import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from x2_kinematics.core import ArmKinematics
from x2_kinematics.model_config import selected_urdf
from x2_kinematics.real_grasp import prepare, write, digest


def urdf_transform(urdf, q, base, child):
    robot = ET.parse(urdf).getroot()
    by_child = {j.find('child').get('link'):j for j in robot.findall('joint')}
    def visit(link):
        if link == base:
            return np.eye(4)
        joint = by_child[link]
        origin = joint.find('origin')
        T = np.eye(4)
        if origin is not None:
            T[:3, 3] = np.fromstring(origin.get('xyz','0 0 0'), sep=' ')
            T[:3, :3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy','0 0 0'), sep=' ')).as_matrix()
        if joint.get('type') in ('continuous','revolute'):
            name = joint.get('name')
            if name not in q:
                raise ValueError('Missing synchronized encoder for camera chain: '+name)
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            A = np.eye(4); A[:3, :3] = Rotation.from_rotvec(axis*q[name]).as_matrix()
            T = T@A
        return visit(joint.find('parent').get('link'))@T
    return visit(child)


def analyze(capture, probe, predictions, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    capture = Path(capture)
    meta = json.loads((capture/'metadata.json').read_text(encoding='utf-8'))
    factory = json.loads(Path(probe).read_text(encoding='utf-8'))
    states = meta['joint_states']
    for kind in ('head','waist','arm'):
        if abs(states[kind]['source_ns']-meta['depth_source_ns']) > 40e6:
            raise ValueError('Joint/image source timestamps differ by more than 40 ms')
    rgb_frame, depth_frame = meta['rgb']['frame_id'], meta['depth']['frame_id']
    t = factory['transforms'][rgb_frame+' -> '+depth_frame]
    T_rgb_depth = np.eye(4)
    T_rgb_depth[:3, :3] = Rotation.from_quat(t['quaternion_xyzw']).as_matrix()
    T_rgb_depth[:3, 3] = t['xyz_m']
    head_q = {j['name']:j['position'] for j in states['head']['joints']}
    T_torso_rgb = urdf_transform(selected_urdf(), head_q, 'torso_link', rgb_frame)
    cal = dict(coordinate_frame='torso_link', rgb_optical_frame=rgb_frame, depth_optical_frame=depth_frame,
        T_torso_depth_optical=T_torso_rgb@T_rgb_depth,
        T_rgb_optical_depth_optical=T_rgb_depth,
        T_control_grip=dict(left=None,right=None), head_configuration_verified=True,
        rgb_depth_extrinsic_verified=True, camera_to_robot_measured=False,
        tcp_calibration_verified=False, approach_collision_checked=False,
        workspace_bounds_torso_m=[[.05,-.8,-.7],[1.,.8,.5]], depth_range_m=[.15,2.],
        transform_provenance='Factory published RGB->depth TF plus selected URDF with synchronized head encoders; no measured hand-eye calibration',
        head_encoders=head_q, urdf_sha256=digest(selected_urdf()), factory_tf=t)
    write(output/'nominal_calibration.json', cal)
    counts = prepare(capture, output/'nominal_calibration.json', output/'observations', predictions=predictions)
    summary = dict(counts=counts, cloud_geometry={}, camera_to_robot_measured=False,
        grasp_tcp_known=False, actual_grasp_test=False, robot_motion_commands_sent=0,
        joint_depth_skew_ms={k:(v['source_ns']-meta['depth_source_ns'])*1e-6 for k,v in states.items()})
    for role in ('plug','socket'):
        with np.load(output/'observations'/(role+'_observations.npz')) as z:
            xyz = z['xyz']
        summary['cloud_geometry'][role] = dict(median_torso_m=np.median(xyz,axis=0),
            quantile_extent_m=np.quantile(xyz,.99,axis=0)-np.quantile(xyz,.01,axis=0),
            pca_extent_m=np.sqrt(np.linalg.eigvalsh(np.cov(xyz.T)))*np.sqrt(12))
    q_lookup = {j['name']:j['position'] for j in states['arm']['joints']}
    mount = json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf-8'))
    summary['control_points_torso_m'] = {}
    summary['flange_projection_pixels'] = {}
    summary['planning_limit_violations'] = {}
    import cv2
    from PIL import Image, ImageDraw
    with np.load(capture/'rgbd.npz') as z:
        image = Image.fromarray(z['rgb'])
    draw = ImageDraw.Draw(image)
    predictions_data = json.loads(Path(predictions).read_text(encoding='utf-8'))
    for d in predictions_data['detections']:
        colour = '#02d6a4' if d['label']=='plug' else '#ffb43a'
        if d.get('polygon_xy'):
            draw.line(d['polygon_xy']+[d['polygon_xy'][0]],fill=colour,width=3)
        draw.text(d['xyxy'][:2],d['label']+' '+str(round(d['confidence'],3)),fill=colour)
    for side in ('left','right'):
        arm = ArmKinematics(selected_urdf(), side)
        q = np.array([q_lookup[n] for n in arm.joint_names])
        summary['planning_limit_violations'][side] = [dict(joint=n,position_rad=float(v),
            lower_rad=float(lo),upper_rad=float(hi)) for n,v,lo,hi in zip(arm.joint_names,q,arm.lower,arm.upper)
            if not lo <= v <= hi]
        # This is a geometric observation, not IK or a motion target. Preserve
        # encoder values outside planning limits and report the violations.
        control = urdf_transform(selected_urdf(),q_lookup,'torso_link',side+'_wrist_roll_link')@np.asarray(mount['wrist_from_sensor'][side])
        summary['control_points_torso_m'][side] = control[:3,3]
        local = (np.linalg.inv(T_torso_rgb)@np.r_[control[:3,3],1])[:3]
        pixel = cv2.projectPoints(local[None],np.zeros(3),np.zeros(3),np.array(meta['rgb']['K']),np.array(meta['rgb']['D']))[0][0,0]
        summary['flange_projection_pixels'][side] = pixel
        if local[2]>0:
            x,y=map(float,pixel);draw.ellipse([x-7,y-7,x+7,y+7],outline='#00c4ff',width=3)
            draw.text((x+8,y),side+' control (nominal)',fill='#00c4ff')
    image.save(output/'detection_and_nominal_flange_projection.png')
    write(output/'summary.json', summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(11,4.5))
    for ax,role,colour in zip(axes,('plug','socket'),('#007f68','#b05f00')):
        with np.load(output/'observations'/(role+'_observations.npz')) as z:xyz=z['xyz']
        centered=(xyz-np.median(xyz,axis=0))*1000
        _,_,V=np.linalg.svd(centered,full_matrices=False)
        pca=centered@V.T
        scatter=ax.scatter(pca[:,0],pca[:,1],c=pca[:,2],s=3,cmap='viridis')
        ax.set_title(f'{role}: {len(xyz)} real observed depth points')
        ax.set_xlabel('PCA axis 1 (mm)');ax.set_ylabel('PCA axis 2 (mm)');ax.axis('equal')
        fig.colorbar(scatter,ax=ax,label='PCA axis 3 (mm)')
    fig.suptitle('Real RGB-D mask clouds; no CAD points; nominal torso extrinsic')
    fig.tight_layout();fig.savefig(output/'real_observed_pointclouds.png',dpi=170);plt.close(fig)
    return summary


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('capture','probe','predictions','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();result=analyze(a.capture,a.probe,a.predictions,a.output)
    print(json.dumps(result,default=lambda v:v.tolist()))
