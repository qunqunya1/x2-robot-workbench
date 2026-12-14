"""Head-only RGBD/observed-reference registration and physical X2 dual grasp.

Fixed-base simulation only. Original files/model selection remain unchanged.
Native OmniPicker hinge axes/ranges, simplified coupled position actuation;
native convex finger collision against free connector grasp boxes. No weld
or attachment to fingers. Robot self/table collision disabled for this pilot.
"""
from __future__ import annotations
import os
for k in ('OMP_NUM_THREADS','MKL_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[k]='1'
import argparse,hashlib,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np,mujoco,cv2
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from PIL import Image
from .simulate import build_scene,joint_indices,KP,KD
from .model_config import selected_urdf
from .core import ArmKinematics,IKOptions
from .__main__ import DEMO_Q
from .pinocchio_backend import PinocchioDynamics
from .cartesian_impedance import DualArmCartesianImpedance
from .dual_wrench import JointFeedback
from .flange_sensor import VirtualFlangeSensorEstimator
ROOT=Path(__file__).resolve().parents[1];SIDES=('left','right');ROLES=('plug','socket');PARTS=('DT06-6S','DT04-6P')
CAD=ROOT.parents[1]/'connector_registration/assets/real_connectors'
WIDTH,HEIGHT,FOV=1920,1080,60.

def write(p,value):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(value,ensure_ascii=False,indent=2,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)),encoding='utf8')
def numbers(v):return ' '.join(format(float(x),'.12g') for x in np.asarray(v).ravel())
def transform(p,R=None):
    T=np.eye(4);T[:3,3]=p
    if R is not None:T[:3,:3]=R
    return T
def quat(R):return Rotation.from_matrix(R).as_quat()[[3,0,1,2]]
def smooth(t):return float((lambda x:x*x*x*(10+x*(-15+6*x)))(np.clip(t,0,1)))

class GraspScene:
    def __init__(self,folder):
        self.folder=Path(folder);self.folder.mkdir(parents=True,exist_ok=True);base=self.folder/'robot_import';base.mkdir(exist_ok=True)
        _,_,self.base_metadata=build_scene(base);root=ET.parse(base/'scene.xml').getroot();world=root.find('worldbody');asset=root.find('asset');act=root.find('actuator')
        root.find('visual/global').set('offwidth',str(WIDTH));root.find('visual/global').set('offheight',str(HEIGHT));root.find('visual').append(ET.Element('map',znear='.002',zfar='4'))
        self.reach=json.loads((ROOT/'reports/connector_grasp_development_v1/reachability.json').read_text(encoding='utf8'))
        self.selection=self.reach['selected'];self.top=self.selection['world_top_z'];self.tools={s:np.array(t) for s,t in self.reach['tools'].items()};self.cfg=json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf8'))
        self.disabled=[];self.pad_names={s:[] for s in SIDES}
        for body in world.iter('body'):
            name=body.get('name','')
            for g in body.findall('geom'):
                if int(g.get('contype','1')) or int(g.get('conaffinity','1')):
                    self.disabled.append(dict(geom=g.get('name'),body=name));g.set('contype','0');g.set('conaffinity','0')
                if name in ('L_hand_narrow3_Link','L_hand_wide3_Link','R_hand_narrow3_Link','R_hand_wide3_Link') and g.get('group','0')!='1':
                    # Imported visual geoms have group1; activate only native collision geom.
                    if g.get('density')=='0':continue
                    side='left' if name.startswith('L_') else 'right';g.set('contype','4');g.set('conaffinity','2');g.set('friction','1.2 .02 .002');g.set('solref','.004 1');g.set('solimp','.95 .99 .001');self.pad_names[side].append(g.get('name'))
        for side,prefix in zip(SIDES,('L','R')):
            for kind,jname,lo,hi in (('narrow',side+'_claw_joint',-1,0),('wide',prefix+'_hand_wide1_joint',0,1)):
                body=world.find(f".//body[@name='{prefix}_hand_{kind}1_Link']");ET.SubElement(body,'joint',name=jname,type='hinge',axis='0 0 -1',limited='true',range=f'{lo} {hi}',armature='.0001',damping='.02')
                ET.SubElement(act,'position',name=jname+'_servo',joint=jname,kp='6',kv='.12',ctrlrange=f'{lo} {hi}',forcerange='-.5 .5')
        equality=root.find('equality')
        if equality is None:equality=ET.SubElement(root,'equality')
        for side,prefix in zip(SIDES,('L','R')):ET.SubElement(equality,'joint',name=side+'_claw_mimic',joint1=prefix+'_hand_wide1_joint',joint2=side+'_claw_joint',polycoef='0 -1 0 0 0',solref='.004 1')
        floor=world.find("geom[@name='floor']");floor.set('contype','1');floor.set('conaffinity','10')
        ET.SubElement(world,'geom',name='grasp_table',type='box',pos=numbers([.40,0,self.top-.025]),size='.28 .38 .025',rgba='.60 .64 .67 1',contype='1',conaffinity='10',friction='.8 .01 .001')
        for y in (-.29,.29):ET.SubElement(world,'geom',name='table_leg_'+str(y),type='box',pos=numbers([.5,y,(-.73+self.top-.05)/2]),size=numbers([.025,.025,(self.top-.05+.73)/2]),rgba='.32 .36 .40 1',contype='0',conaffinity='0')
        camera_body=world.find(".//body[@name='rgbd_head_front']");ET.SubElement(camera_body,'camera',name='head_rgbd',pos='0 0 0',quat='0 1 0 0',fovy=str(FOV))
        self.nominal={};self.half={};self.nominal_tcp={}
        for i,(role,part,side) in enumerate(zip(ROLES,PARTS,SIDES)):
            with np.load(CAD/(part+'.npz')) as z:v=z['vertices'];f=z['faces']
            low,high=v.min(0),v.max(0);half=(high-low)/2;self.half[role]=half;center=(high+low)/2
            ET.SubElement(asset,'mesh',name=role+'_cad',vertex=numbers(v-center),face=numbers(f).replace('.0',''))
            T=np.array(self.selection['solutions'][side]['target_torso']);T[2,3]+= .15507065;T[2,3]=self.top+half[1];self.nominal_tcp[side]=T
            closing=T[:3,1];R=np.column_stack((closing,[0,0,1],np.cross(closing,[0,0,1])));P=transform(T[:3,3],R);self.nominal[role]=P
            b=ET.SubElement(world,'body',name=role+'_free',pos=numbers(P[:3,3]),quat=numbers(quat(R)));ET.SubElement(b,'freejoint',name=role+'_freejoint');ET.SubElement(b,'inertial',pos='0 0 0',mass='.035' if role=='plug' else '.045',diaginertia='.000005 .000005 .000004')
            ET.SubElement(b,'geom',name=role+'_visual',type='mesh',mesh=role+'_cad',rgba='.95 .30 .045 1' if i==0 else '.055 .25 .85 1',contype='0',conaffinity='0',group='2',density='0')
            ET.SubElement(b,'geom',name=role+'_grasp_box',type='box',size=numbers(half),rgba='0 0 0 0',contype='2',conaffinity='7',group='5',friction='1.2 .02 .002',solref='.004 1',solimp='.95 .99 .001',mass='0')
            tail=P[:3,3]-P[:3,2]*half[2];ET.SubElement(b,'site',name=role+'_cord_attach',pos=numbers([0,0,-half[2]]),size='.001',rgba='0 0 0 0')
            anchor=tail-P[:3,2]*.050;anchor[2]=self.top+.002
            # A fixed root, six ball-jointed flexible links,60mm total,50mm spacing.
            def points(a):
                t=np.linspace(0,1,7);p=anchor[None,:]+t[:,None]*(tail-anchor);p[:,2]+=a*np.sin(np.pi*t);return p
            lo,hi=0.,.05
            for _ in range(40):
                a=(lo+hi)/2
                if np.linalg.norm(np.diff(points(a),axis=0),axis=1).sum()<.060:lo=a
                else:hi=a
            ps=points((lo+hi)/2);baseb=ET.SubElement(world,'body',name=role+'_anchor',pos=numbers(anchor));parent=baseb
            for k in range(6):
                offset=np.zeros(3) if k==0 else ps[k]-ps[k-1];link=ET.SubElement(parent,'body',name=role+f'_cord_{k}',pos=numbers(offset));ET.SubElement(link,'joint',name=role+f'_cord_joint{k}',type='ball',damping='.0001',stiffness='.00002');delta=ps[k+1]-ps[k]
                ET.SubElement(link,'geom',name=role+f'_cord_geom{k}',type='capsule',fromto=numbers(np.r_[np.zeros(3),delta]),size='.0008',mass='.0003',rgba='.035 .04 .045 1',contype='8',conaffinity='1',friction='.6 .01 .001')
                if k==5:ET.SubElement(link,'site',name=role+'_cord_end',pos=numbers(delta),size='.001',rgba='0 0 0 0')
                parent=link
            ET.SubElement(equality,'connect',name=role+'_cord_connection',site1=role+'_cord_end',site2=role+'_cord_attach',solref='.01 1')
        urdf=selected_urdf(collision=True);u=ET.parse(urdf).getroot();assets={}
        for mesh in u.findall('.//mesh'):
            p=(urdf.parent/mesh.get('filename')).resolve();assets[p.name]=p.read_bytes()
        self.xml=ET.tostring(root,encoding='unicode');(self.folder/'scene.xml').write_text(self.xml,encoding='utf8');self.model=mujoco.MjModel.from_xml_string(self.xml,assets);self.model.opt.iterations=100;self.model.opt.noslip_iterations=5
        self.arms={s:ArmKinematics(selected_urdf(),s,tip_from_tcp=self.tools[s]) for s in SIDES};self.qi,self.vi=joint_indices(self.model,self.arms);self.gids={s:[self.model.geom(n).id for n in self.pad_names[s]] for s in SIDES};assert all(len(g)==2 for g in self.gids.values()),self.pad_names
        self.finger_joints=[('left_claw_joint',-1),('L_hand_wide1_joint',1),('right_claw_joint',-1),('R_hand_wide1_joint',1)]
        write(self.folder/'scene_receipt.json',dict(table_height_m=self.selection['table_height_m'],table_world_z=self.top,parts=PARTS,grasp_tcp_wrist_transforms=self.tools,camera=dict(name='head_rgbd',resolution=[WIDTH,HEIGHT],vertical_fov_deg=FOV,intrinsics_source='assumed fov,1080p requested by user',extrinsics_source='selected URDF rgbd_head_front',optical_convention='+Z forward,+X image right,+Y image down; mj camera local rotation Rx(pi)'),native_moving_claws=True,hinges_source='vendor axes/ranges; coupled position servo gains and torque are simulation assumptions',gripper_contact_geoms=self.pad_names,disabled_robot_collisions=self.disabled,robot_self_table_collisions_disabled=True,native_finger_connector_contact_enabled=True,connector_table_contact_enabled=True,cable=dict(length_m=.060,anchor_spacing_m=.050,links=6,flexible=True),object_finger_weld=False,object_collision='bounding boxes for grasp; original DT6 CAD visual',hardware_commands=False))
    def data(self,seed=None):
        m=self.model;d=mujoco.MjData(m);d.qpos[self.qi]=np.r_[DEMO_Q['left'],DEMO_Q['right']]
        for n,s in self.finger_joints:d.joint(n).qpos[0]=s*.45
        rng=np.random.default_rng(seed) if seed is not None else None
        for role in ROLES:
            T=self.nominal[role].copy()
            if rng is not None:T[:2,3]+=rng.uniform(-.003,.003,2);T[:3,:3]=Rotation.from_euler('z',rng.uniform(-5,5),degrees=True).as_matrix()@T[:3,:3]
            d.joint(role+'_freejoint').qpos[:]=np.r_[T[:3,3],quat(T[:3,:3])]
        mujoco.mj_forward(m,d);return d

def camera_cloud(scene,d,folder,minimum_points=100):
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True);m=scene.model;renderer=mujoco.Renderer(m,height=HEIGHT,width=WIDTH);option=mujoco.MjvOption();option.geomgroup[5]=0
    try:
        renderer.update_scene(d,camera='head_rgbd',scene_option=option);rgb=renderer.render().copy();renderer.enable_depth_rendering();depth=renderer.render().copy()
    finally:renderer.close()
    Image.fromarray(rgb).save(folder/'head_rgb.png');np.save(folder/'head_depth_m.npy',depth)
    cid=m.camera('head_rgbd').id;R=d.cam_xmat[cid].reshape(3,3);p=d.cam_xpos[cid].copy();f=HEIGHT/(2*np.tan(np.deg2rad(FOV)/2));cx=(WIDTH-1)/2;cy=(HEIGHT-1)/2
    v,u=np.indices(depth.shape);local=np.stack(((u-cx)*depth/f,-(v-cy)*depth/f,-depth),axis=-1);world=local@R.T+p
    workspace=(world[:,:,0]>.22)&(world[:,:,0]<.55)&(abs(world[:,:,1])<.27)&(world[:,:,2]>scene.top+.002)&(world[:,:,2]<scene.top+.09)&(depth<1.5)
    red,green,blue=[rgb[:,:,i].astype(float) for i in range(3)];masks={'plug':workspace&(red>1.5*green)&(red>2*blue)&(red>70),'socket':workspace&(blue>1.4*red)&(blue>1.2*green)&(blue>50)};clouds={}
    overlay=rgb.copy()
    for role,mask in masks.items():
        count,labels,stats,_=cv2.connectedComponentsWithStats(mask.astype('uint8'),8)
        if count>1:mask=labels==(1+np.argmax(stats[1:,cv2.CC_STAT_AREA]))
        pts=world[mask];assert len(pts)>=minimum_points,(role,len(pts));clouds[role]=pts;np.savez_compressed(folder/(role+'_observed.npz'),points_world_m=pts,colors=rgb[mask]/255.,source='one head depth image,RGB color foreground,not simulator segmentation');overlay[mask]=np.array([255,100,50] if role=='plug' else [30,170,255])
    Image.fromarray(overlay).save(folder/'head_foreground.png');write(folder/'camera_calibration.json',dict(width=WIDTH,height=HEIGHT,K=[[f,0,cx],[0,f,cy],[0,0,1]],T_world_camera=transform(p,R),depth_convention='metric optical z,not radial range',perception_cameras=1,simulator_segmentation_used=False,points={r:len(p) for r,p in clouds.items()}));return clouds

def register_tabletop(reference,current):
    # Known planar support constrains roll/pitch; fit x/y/yaw from visible surfaces.
    src=reference[::max(1,len(reference)//5000)];dst=current[::max(1,len(current)//7000)];tree=cKDTree(dst);T=np.eye(4);T[:2,3]=np.median(dst,0)[:2]-np.median(src,0)[:2]
    for threshold in (.012,.006,.003,.0015):
        for _ in range(25):
            moved=src@T[:3,:3].T+T[:3,3];dist,ix=tree.query(moved);keep=dist<min(threshold,float(np.quantile(dist,.85)));assert keep.sum()>40,'Too few visible point matches'
            a,b=moved[keep,:2],dst[ix[keep],:2];ma,mb=a.mean(0),b.mean(0);U,_,V=np.linalg.svd((a-ma).T@(b-mb));R=V.T@U.T
            if np.linalg.det(R)<0:V[-1]*=-1;R=V.T@U.T
            delta=np.eye(4);delta[:2,:2]=R;delta[:2,3]=mb-R@ma;T=delta@T
            if np.linalg.norm(delta[:2,3])<2e-6 and abs(np.arctan2(R[1,0],R[0,0]))<1e-5:break
    dist,_=tree.query(src@T[:3,:3].T+T[:3,3]);return T,dict(rmse_mm=float(np.sqrt(np.mean(np.sort(dist)[:round(.8*len(dist))]**2))*1000),visible_inlier_fraction=float(np.mean(dist<.002)),roll_pitch='constrained by horizontal table',uses_current_object_truth=False,uses_CAD_points=False)

class Runner:
    def __init__(self,scene,folder,seed):
        self.e=scene;self.m=scene.model;self.d=scene.data(seed);self.folder=Path(folder);self.folder.mkdir(exist_ok=True,parents=True);self.records=[];self.estimates=[];self.latest=None;self.phase='settle';self.qtarget=self.d.qpos[scene.qi].copy();self.grip=np.full(4,.45);self.targets=None;self.invalid=0;self.saturation=0;self.close_enabled=True
        self.dynamics=PinocchioDynamics(rotor_inertia=.005,viscous_damping=.03,tip_from_tcp=scene.tools);self.sensor=VirtualFlangeSensorEstimator(PinocchioDynamics(rotor_inertia=.005,viscous_damping=.03),wrist_from_sensor=scene.cfg['wrist_from_sensor'],sensor_convention='environment_on_robot',calibration_confirmed=False)
        self.controller=DualArmCartesianImpedance(self.dynamics,stiffness=[800,800,800,8,8,8],damping=[55,55,55,1.4,1.4,1.4],q_rest=self.qtarget,max_force_N=20,max_moment_Nm=2,max_position_error_m=.08,max_orientation_error_rad=.5)
    def contacts(self,side,role):
        box=self.m.geom(role+'_grasp_box').id;answer={g:0 for g in self.e.gids[side]}
        for c in self.d.contact:
            if box in (c.geom1,c.geom2):
                other=int(c.geom2) if c.geom1==box else int(c.geom1)
                if other in answer:answer[other]+=1
        return list(answer.values())
    def true_wrench_sensor(self):
        out=np.zeros((2,6))
        for i,side in enumerate(SIDES):
            b=self.m.body(side+'_wrist_roll_link').id;T=transform(self.d.xpos[b],self.d.xmat[b].reshape(3,3))@np.array(self.e.cfg['wrist_from_sensor'][side]);R=T[:3,:3];p=T[:3,3]
            for k,c in enumerate(self.d.contact):
                ids=[int(c.geom1),int(c.geom2)];robot=[g in self.e.gids[side] for g in ids]
                if sum(robot)!=1:continue
                wrench=np.zeros(6);mujoco.mj_contactForce(self.m,self.d,k,wrench);W=c.frame.reshape(3,3).T;sign=1 if robot[1] else -1;F=sign*(W@wrench[:3]);M=sign*(W@wrench[3:])+np.cross(c.pos-p,F);out[i]+=np.r_[R.T@F,R.T@M]
        return out
    def step(self,seconds,callback=None):
        n=round(seconds/.001)
        for k in range(n):
            if callback is not None:callback(k/max(1,n-1))
            q=self.d.qpos[self.e.qi].copy();dq=self.d.qvel[self.e.vi].copy()
            if self.targets is None:request=KP*(self.qtarget-q)-KD*dq+self.dynamics.gravity(q)
            else:
                cmd=self.controller.compute(q,dq,self.targets);self.invalid+=int(not cmd.valid);request=cmd.predicted_total_torque_Nm
            tau=np.clip(request,-self.dynamics.effort_limits,self.dynamics.effort_limits);saturated=np.abs(request-tau)>1e-7;self.saturation+=int(any(saturated));self.d.ctrl[:14]=tau
            for i,(name,sign) in enumerate(self.e.finger_joints):self.d.ctrl[14+i]=sign*self.grip[i]
            mujoco.mj_fwdActuation(self.m,self.d)
            estimate=self.sensor.update(JointFeedback(float(self.d.time),q,dq,self.d.qfrc_actuator[self.e.vi].copy(),'measured',tuple(any(saturated[s]) for s in (slice(0,7),slice(7,14)))))
            if estimate is not None:
                self.latest=estimate;self.estimates.append(dict(time=float(self.d.time),phase=self.phase,wrench=estimate.wrench.copy(),valid=estimate.valid.copy(),truth_contact_sensor_evaluation_only=self.true_wrench_sensor(),reasons=estimate.reasons))
            mujoco.mj_step(self.m,self.d);mujoco.mj_forward(self.m,self.d)
            if not np.isfinite(self.d.qpos).all():raise RuntimeError('Nonfinite physics state')
            if self.d.time*1000%20<1.01:
                self.records.append(dict(time=float(self.d.time),phase=self.phase,qpos=self.d.qpos.copy(),qvel=self.d.qvel.copy(),object_position=np.array([self.d.xpos[self.m.body(r+'_free').id] for r in ROLES]),contacts=np.array([self.contacts(s,r) for s,r in zip(SIDES,ROLES)])))
    def joint_move(self,target,seconds):
        start=self.qtarget.copy();self.step(seconds,lambda x:setattr(self,'qtarget',start+smooth(x)*(target-start)))
    def run(self,reference):
        results={};self.step(.8);observed=camera_cloud(self.e,self.d,self.folder/'head_observation');self.initial={r:self.d.xpos[self.m.body(r+'_free').id].copy() for r in ROLES};plans={}
        for side,role in zip(SIDES,ROLES):
            delta,quality=register_tabletop(reference[role],observed[role]);target=delta@self.e.nominal_tcp[side];target[2,3]-=.15507065;hover=target.copy();hover[2,3]+=.035;lift=target.copy();lift[2,3]+=.025
            seed=np.array(self.e.selection['solutions'][side]['q']);opts=IKOptions(max_seed_change_rad=.8,max_iterations=200,position_tolerance_m=5e-5,orientation_tolerance_rad=.0005);sol=[]
            for T in (hover,target,lift):
                ik=self.e.arms[side].ik(T,seed,opts);assert ik.success,(side,'IK failed',ik.reason,ik.position_error_m,ik.orientation_error_rad);sol.append(ik.q_rad);seed=ik.q_rad
            plans[side]=dict(delta=delta,target=target,hover=hover,lift=lift,q=sol,registration=quality)
            true_center=self.initial[role];quality['position_error_evaluation_only_mm']=float(np.linalg.norm((delta@self.e.nominal_tcp[side])[:3,3]-true_center)*1000)
        write(self.folder/'perception_and_ik.json',plans)
        for index,(side,role) in enumerate(zip(SIDES,ROLES)):
            plan=plans[side];section=slice(index*7,(index+1)*7);other=SIDES[1-index]
            if index==1:
                # Return to joint PD with targets taken from current encoders;
                # left remains near its lifted pose, not reset to a stale target.
                self.qtarget=self.d.qpos[self.e.qi].copy();self.targets=None
            self.phase=side+'_approach';qgoal=self.qtarget.copy();qgoal[section]=plan['q'][0];self.joint_move(qgoal,2.5);self.step(.3)
            self.phase=side+'_descend';qgoal[section]=plan['q'][1];self.joint_move(qgoal,1.5);self.step(.3)
            self.phase=side+'_close';self.step(1.0,lambda x:self.grip.__setitem__(slice(index*2,index*2+2),.45*(1-smooth(x)) if self.close_enabled else .45))
            q=self.d.qpos[self.e.qi];self.targets={s:self.dynamics.pose(q,s) for s in SIDES};self.phase=side+'_lift';start=self.targets[side].copy()
            self.step(1.6,lambda x:self.targets[side].__setitem__((slice(0,3),3),start[:3,3]+[0,0,.025*smooth(x)]))
            self.phase=side+'_hold';self.step(1.0);height=(self.d.xpos[self.m.body(role+'_free').id][2]-self.initial[role][2])*1000;counts=self.contacts(side,role)
            results[role]=dict(success=bool(height>15 and min(counts)>0),height_gain_mm=float(height),bilateral_contacts=counts,estimated_wrench_available=self.latest is not None,estimated_wrench_valid=self.latest.valid.tolist() if self.latest else None)
            print('X2_GRASP',side,results[role],flush=True)
        self.phase='dual_hold';self.step(1.5)
        for side,role in zip(SIDES,ROLES):
            h=(self.d.xpos[self.m.body(role+'_free').id][2]-self.initial[role][2])*1000;contacts=self.contacts(side,role);results[role].update(final_height_gain_mm=float(h),final_bilateral_contacts=contacts,success=bool(results[role]['success'] and h>15 and min(contacts)>0))
        self.save();post=camera_cloud(self.e,self.d,self.folder/'head_after_grasp',minimum_points=0);tail=[r for r in self.estimates if r['phase']=='dual_hold' and r['time']>self.d.time-.6];estimate=np.array([r['wrench'] for r in tail]);truth=np.array([r['truth_contact_sensor_evaluation_only'] for r in tail]);valid=np.array([r['valid'] for r in tail]);error=estimate-truth
        wrench=dict(tail_samples=len(tail),valid_fraction=valid.mean(0),force_rmse_N=np.sqrt(np.mean(np.sum(error[:,:,:3]**2,axis=2),axis=0)),moment_rmse_Nm=np.sqrt(np.mean(np.sum(error[:,:,3:]**2,axis=2),axis=0)),mean_estimated_sensor_wrench=estimate.mean(0),mean_contact_truth_sensor_wrench=truth.mean(0),scope='Joint-state/actual simulated actuator-torque residual only; contact truth evaluation only. Moving gripper inertia differs from frozen Pinocchio hand; no hardware noise/calibration evidence.')
        hold=[r for r in self.records if r['phase']=='dual_hold']
        for index,role in enumerate(ROLES):
            fraction=float(np.mean([np.min(r['contacts'][index])>0 for r in hold]));minimum=float(min((r['object_position'][index,2]-self.initial[role][2])*1000 for r in hold));results[role].update(dual_hold_bilateral_fraction=fraction,dual_hold_min_height_gain_mm=minimum);results[role]['success']=bool(results[role]['success'] and fraction>=.95 and minimum>15)
        result=dict(success=all(r['success'] for r in results.values()),parts=results,wrench_estimation=wrench,controller_invalid_updates=self.invalid,torque_saturation_steps=self.saturation,perception_cameras=1,postgrasp_visible_points={r:len(p) for r,p in post.items()},simulation_only=True,physical_grasp=True,weld_attachment=False,assembly_attempted=False,scope='Collision-filtered grasp pilot,not full collision-safe transfer or assembly success rate');write(self.folder/'result.json',result);return result
    def save(self):
        np.savez_compressed(self.folder/'rollout.npz',**{k:np.array([r[k] for r in self.records]) for k in self.records[0]});np.savez_compressed(self.folder/'estimated_wrench.npz',**{k:np.array([r[k] for r in self.estimates]) for k in ('time','phase','wrench','valid','truth_contact_sensor_evaluation_only')})

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--seeds',type=int,nargs='+',default=[4201001]);p.add_argument('--no-close',action='store_true');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);scene=GraspScene(a.output/'model');reference=camera_cloud(scene,scene.data(),a.output/'head_reference');write(a.output/'protocol.json',dict(seeds=a.seeds,negative_control_no_close=a.no_close,declared_before_trials=True,scope='Head-only observed pointcloud local table-constrained registration + native hinge physical grasp + joint-torque wrench estimator. No SAC/full assembly.',success='Both parts lift>15mm throughout dual hold1.5s, bilateral contacts>=95% of saved holdstates and final contacts; negative control intentionally doesnot close',reference='Single head depth of known standard placements,not CAD-sampled points',sources={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (Path(__file__),selected_urdf(),selected_urdf(collision=True),ROOT/'configs/active_robot_model.json')}));rows=[]
    for seed in a.seeds:
        runner=Runner(scene,a.output/f'seed{seed}',seed);runner.close_enabled=not a.no_close
        try:r=runner.run(reference);r['negative_control_no_close']=bool(a.no_close);write(runner.folder/'result.json',r)
        except Exception as exc:
            if runner.records:runner.save()
            r=dict(success=False,error=repr(exc));write(runner.folder/'result.json',r)
        rows.append(dict(seed=seed,result=r));write(a.output/'results.json',rows);print('X2_TRIAL',seed,r.get('success'),r.get('error'),flush=True)
    write(a.output/'completed.json',dict(trials=len(rows),successes=sum(x['result']['success'] for x in rows)))

if __name__=='__main__':main()
