"""Actual Panda-method transfer: call frozen v187/171/190 implementations.

Reuse original full6D registration with X2-head captured standard reference, observed quantile
grasp, planner and impedance class. No fixed object-height or XY-only matching.
X2 adapters: robot FK/IK/TCP/actuation, one calibrated RGBD, reachable hover.
"""
from __future__ import annotations
import os
for k in ('OMP_NUM_THREADS','MKL_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[k]='1'
import ast,hashlib,json,argparse,sys,subprocess,traceback
from pathlib import Path
import numpy as np,mujoco
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from .connector_grasp_v2 import GraspScene,Runner,camera_cloud,write,transform,ROOT,SIDES,ROLES,PARTS,WIDTH,HEIGHT,FOV,KP,KD
from .core import IKOptions
from .dual_wrench import JointFeedback
PANDA=ROOT.parent/'dual_arm_peg_in_hole';SOURCE=PANDA/'experiments/cross_embodiment_eval_20261025';REF=Path('E:/robotics_experiments/tabletop_observed_reference_v185_20261028');ARM_SIDE=dict(master='left',slave='right');ARM_ROLE=dict(master='plug',slave='socket')

def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def function_source(file,name):
    text=Path(file).read_text(encoding='utf8');node=next(n for n in ast.parse(text).body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name==name);return ast.get_source_segment(text,node)+'\n'

def load_panda_code(folder):
    # Load exact definitions without importing unrelated Panda training stacks.
    ns=dict(np=np,mujoco=mujoco,Rotation=Rotation,Path=Path,write=write,rotation_error=lambda current,target:Rotation.from_matrix(target@current.T).as_rotvec())
    definitions={}
    for file,name in ((PANDA/'controllers/cartesian_impedance_controller.py','CartesianImpedanceController'),(SOURCE/'tabletop_grasp_v190.py','joint_plan_move'),(SOURCE/'splayed_grasp_select_v171.py','top_select'),(SOURCE/'tabletop_grasp_v190.py','planned_top_grasp')):
        raw=function_source(file,name);adapted=raw
        if name=='planned_top_grasp':
            needle="hover[2,3]=max(.46,float(pre[2,3])+.15)";assert adapted.count(needle)==1
            adapted=adapted.replace(needle,"hover[2,3]=float(pre[2,3])+.015").replace('for tilt in (45.,20.,0.):','for tilt in (0.,20.,45.):')
        if name=='top_select':
            adapted=adapted.replace('z=(forward+down)/np.sqrt(2.)','z=down.copy()').replace('for roll in (0,180):','for roll in (0,180,30,-30,150,210):')
        exec(compile(adapted,str(file),'exec'),ns);definitions[name]=dict(source_file=str(file),source_sha256=digest(file),definition_sha256=hashlib.sha256(raw.encode()).hexdigest(),adapted_definition=adapted,changes='X2mechanical approach adaptation: selector startsvertical andtries6rolls; planner vertical/20/45deg order; absolute hover changed. Pointcloud quantile grippingpoint,planner,5mmlift,2shold remain original' if raw!=adapted else 'unchanged definition')
    Original=ns['CartesianImpedanceController']
    class X2Controller(Original):
        def __init__(self,sim,arm,site,**kwargs):
            kwargs['disable_joint_position_actuators']=False;super().__init__(sim,arm,site,**kwargs);sim.owner.active.add(arm)
        def stop(self):super().stop();self.env.owner.active.discard(self.robot)
    ns['CartesianImpedanceController']=X2Controller
    write(Path(folder)/'method_source_receipt.json',dict(definitions=definitions,controller_adapter='Exact original J-transpose spring/damping class; original motor disable flagFalse because X2 backend neutralizes its PD in software and injects torque through actual motors. Gain/force/torque limits inherited.',not_used='connector_grasp_v2.register_tabletop and nominal_tcp action labels are NOT used',registration=str(SOURCE/'tabletop_registration_worker_v187.py'),reference=str(REF)))
    return ns

class Sim:
    def __init__(self,owner):
        self.owner=owner;self.model=owner.m;self.data=owner.d;self.mujoco=mujoco;self.master_actuators=np.arange(7);self.slave_actuators=np.arange(7,14)
    def _joint_names(self,arm):return self.owner.e.arms[ARM_SIDE[arm]].joint_names
    def joint_qpos_id(self,name):return int(self.model.jnt_qposadr[self.model.joint(name).id])
    def joint_dof_id(self,name):return int(self.model.jnt_dofadr[self.model.joint(name).id])
    def section(self,arm):return slice(0,7) if arm=='master' else slice(7,14)
    def get_joint_positions(self,arm):return self.data.qpos[[self.joint_qpos_id(n) for n in self._joint_names(arm)]].copy()
    def set_joint_target(self,arm,q):self.owner.qtarget[self.section(arm)]=q
    def set_joint_torque_command(self,arm,tau):self.owner.extra[self.section(arm)]=tau

class Environment:
    def __init__(self,runner):
        self.r=runner;self.sim=Sim(runner);self.holds={};self.geometry_ids={role:runner.m.geom(role+'_grasp_box').id for role in ROLES};self.table_id=runner.m.geom('grasp_table').id;self.start_poses={}
        self.arm_geoms={}
        for g in range(runner.m.ngeom):
            name=runner.m.body(int(runner.m.geom_bodyid[g])).name or '';self.arm_geoms[g]='master' if name.startswith(('left_','L_')) else 'slave' if name.startswith(('right_','R_')) else None
    @property
    def phase(self):return self.r.phase
    @phase.setter
    def phase(self,p):self.r.phase=p
    def ee_pose(self,arm):
        i=self.r.m.site(arm+'_ee').id;return transform(self.r.d.site_xpos[i].copy(),self.r.d.site_xmat[i].reshape(3,3).copy())
    def body_pose(self,role):
        b=self.r.m.body(role+'_free').id;return transform(self.r.d.xpos[b].copy(),self.r.d.xmat[b].reshape(3,3).copy())@np.linalg.inv(self.r.body_from_center[role])
    def solve(self,arm,target):
        side=ARM_SIDE[arm];T=np.asarray(target).copy();T[2,3]-=.15507065;seed=self.sim.get_joint_positions(arm);options=IKOptions(max_seed_change_rad=6.,max_iterations=180,position_tolerance_m=.00015,orientation_tolerance_rad=.003)
        solver=self.r.e.arms[side];rng=np.random.default_rng(180)
        starts=[seed,np.array(self.r.e.selection['solutions'][side]['q'])]+[rng.uniform(solver.lower+.01,solver.upper-.01) for _ in range(13)]
        for start in starts:
            result=solver.ik(T,start,options)
            if result.success:return result.q_rad
        raise RuntimeError('X2 IK not reachable: '+str((result.position_error_m,result.orientation_error_rad)))
    def fingers(self,arm,width):
        index=0 if arm=='master' else 1;self.r.grip[index*2:index*2+2]=0. if width<=0 else .45
    def contacts(self,role,arm):
        vals=self.r.contacts(ARM_SIDE[arm],role);box=self.geometry_ids[role];table=any({int(c.geom1),int(c.geom2)}=={box,self.table_id} for c in self.r.d.contact);return dict(counts=dict(zip(('left','right'),vals)),table_contact=table)
    def step(self,n=1):
        for _ in range(n):
            for arm,(controller,target) in list(self.holds.items()):controller.update(target[:3,3],target[:3,:3])
            self.r.physics_tick()

class Vision:
    def __init__(self,runner,folder,seed):
        self.r=runner;self.e=runner.env;self.folder=Path(folder);self.folder.mkdir(parents=True);self.seed=seed;self.attached=set();self.updates=[];self.anchor={role:dict(ee=self.e.ee_pose(arm),body=runner.e.nominal[role]@np.linalg.inv(runner.body_from_center[role])) for role,arm in zip(ROLES,('master','slave'))}
        worker=ROOT/'tools/panda_registration_bridge.py';python=ROOT.parents[1]/'connector_registration/.venv/Scripts/python.exe';self.p=subprocess.Popen([str(python),'-u',str(worker),str(REF/'body_frame_observed_reference.npz'),str(REF/'identity_reference_frame.npz')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding='utf8',cwd=PANDA,creationflags=subprocess.CREATE_NO_WINDOW);self.receive()
    def receive(self):
        while True:
            line=self.p.stdout.readline()
            if not line:raise RuntimeError('Original Panda registration worker exited')
            try:row=json.loads(line)
            except ValueError:continue
            if row.get('type')=='error':raise RuntimeError(row['error'])
            if row.get('type') in ('ready','result'):return row
    def poses(self):return {role:(self.e.ee_pose(arm)@np.linalg.inv(self.anchor[role]['ee'])@self.anchor[role]['body'] if role in self.attached else self.anchor[role]['body'].copy()) for role,arm in zip(ROLES,('master','slave'))}
    def refresh(self,step=0,priors=None):
        prior=priors if priors is not None else self.poses();index=len(self.updates);folder=self.folder/f'head{index:03d}';clouds=camera_cloud(self.r.e,self.r.d,folder,minimum_points=0);cal=json.loads((folder/'camera_calibration.json').read_text(encoding='utf8'));Tcamera=np.array(cal['T_world_camera']);Ropt=Tcamera[:3,:3]@np.diag([1,-1,-1]);eye=Tcamera[:3,3];poses={};log={}
        for i,role in enumerate(ROLES):
            xyz=clouds[role];missing=len(xyz)<40;result=None
            if missing:
                if role not in self.attached:raise RuntimeError('Single head depth missing unheld '+role)
                T=prior[role].copy()
            else:
                rng=np.random.default_rng(self.seed+index*1009+i*37)
                if len(xyz)>4096:xyz=xyz[rng.choice(len(xyz),4096,False)]
                tree=cKDTree(xyz);_,ix=tree.query(xyz,k=min(96,len(xyz)));neighbors=xyz[ix];d=neighbors-neighbors.mean(1,keepdims=True);cov=np.einsum('nki,nkj->nij',d,d)/len(ix[0]);_,V=np.linalg.eigh(cov);normals=V[:,:,0];normals*=np.where(np.einsum('ij,ij->i',normals,eye-xyz)>=0,1.,-1.)[:,None]
                path=self.folder/f'{role}_{index:03d}_observations.npz';np.savez_compressed(path,xyz=xyz.astype('float32'),normals=normals.astype('float32'),camera_eye=eye[None],camera_R=Ropt[None],camera_K=np.array(cal['K']),views=np.array(1),width=np.array(WIDTH),height=np.array(HEIGHT),raw_unique=np.array(len(clouds[role])))
                job=dict(role=role,parts=['object'],network_file=str(path),initial=dict(object=np.linalg.inv(prior[role]).tolist()),seed=self.seed+i+step);self.p.stdin.write(json.dumps(job)+'\n');self.p.stdin.flush();result=self.receive()['result'];write(self.folder/f'{role}_{index:03d}_registration.json',dict(request=job,result=result))
                if result['object']['fitness']<.5 or result['object']['rmse_mm']>1.5:raise RuntimeError('Original Panda registration quality rejected '+role+': '+str(result['object']))
                T=np.linalg.inv(np.array(result['object']['A']))
            poses[role]=T;truth=self.e.body_pose(role);log[role]=dict(body_estimate=T,points=len(xyz),registration=result,encoder_fallback=missing,evaluation_only_position_mm=float(np.linalg.norm(T[:3,3]-truth[:3,3])*1000),evaluation_only_angle_deg=float(np.degrees(Rotation.from_matrix(T[:3,:3]@truth[:3,:3].T).magnitude())))
        self.anchor={role:dict(ee=self.e.ee_pose(arm),body=poses[role]) for role,arm in zip(ROLES,('master','slave'))};self.updates.append(dict(phase=self.e.phase,roles=log));write(self.folder/'updates.json',self.updates);print('PANDA187_X2',self.e.phase,[(r,log[r]['points'],round(log[r]['evaluation_only_position_mm'],3),round(log[r]['evaluation_only_angle_deg'],2)) for r in ROLES],flush=True);return poses
    def close(self):
        if self.p.poll() is None:self.p.stdin.write('{"quit":true}\n');self.p.stdin.flush();self.p.wait(timeout=30)

class TransferRunner(Runner):
    def __init__(self,scene,folder,seed):
        super().__init__(scene,folder,seed);self.extra=np.zeros(14);self.active=set();self.body_from_center={}
        for role,part in zip(ROLES,PARTS):
            with np.load(ROOT.parents[1]/'connector_registration/assets/real_connectors'/(part+'.npz')) as z:v=z['vertices']
            center=(v.min(0)+v.max(0))/2;front=float(v[:,2].max());B=transform([0,0,-.012-front],np.diag([-1.,-1.,1.]));self.body_from_center[role]=B@transform(center)
        self.env=Environment(self);self.code=load_panda_code(folder)
    def physics_tick(self):
        # One original Panda control tick=2ms, implemented with two X2 1ms steps.
        for _ in range(2):
            q=self.d.qpos[self.e.qi].copy();dq=self.d.qvel[self.e.vi].copy();gravity=self.dynamics.gravity(q);request=KP*(self.qtarget-q)-KD*dq+gravity
            for arm in self.active:
                sl=self.env.sim.section(arm);request[sl]=self.extra[sl]+gravity[sl]-.05*dq[sl]
            tau=np.clip(request,-self.dynamics.effort_limits,self.dynamics.effort_limits);sat=np.abs(tau-request)>1e-7;self.saturation+=int(any(sat));self.d.ctrl[:14]=tau
            for i,(_,sign) in enumerate(self.e.finger_joints):self.d.ctrl[14+i]=sign*self.grip[i]
            mujoco.mj_fwdActuation(self.m,self.d);estimate=self.sensor.update(JointFeedback(float(self.d.time),q,dq,self.d.qfrc_actuator[self.e.vi].copy(),'measured',tuple(any(sat[s]) for s in (slice(0,7),slice(7,14)))))
            if estimate is not None:self.latest=estimate;self.estimates.append(dict(time=float(self.d.time),phase=self.phase,wrench=estimate.wrench.copy(),valid=estimate.valid.copy(),truth_contact_sensor_evaluation_only=self.true_wrench_sensor(),reasons=estimate.reasons))
            mujoco.mj_step(self.m,self.d);mujoco.mj_forward(self.m,self.d)
            if not np.isfinite(self.d.qpos).all():raise RuntimeError('Nonfinite X2 state')
            if self.d.time*1000%20<1.01:self.records.append(dict(time=float(self.d.time),phase=self.phase,qpos=self.d.qpos.copy(),qvel=self.d.qvel.copy(),object_position=np.array([self.d.xpos[self.m.body(r+'_free').id] for r in ROLES]),contacts=np.array([self.contacts(s,r) for s,r in zip(SIDES,ROLES)])))
    def run_transfer(self,seed):
        self.env.step(400);self.env.start_poses={r:self.env.body_pose(r) for r in ROLES};vision=Vision(self,self.folder/'original_perception',seed)
        try:
            choices,initial=self.code['top_select'](self.env,vision,None,None,self.folder,seed)
            results={}
            for role in ROLES:results[role]=self.code['planned_top_grasp'](self.env,vision,None,choices[role],initial,role,self.folder/role,seed)
            self.phase='dual_hold';self.env.step(750);return dict(success=all(r['success'] for r in results.values()),parts=results,method='Actual Panda187/171/190 and original impedance definitions, one head camera,5mm lift/2shold',SAC_used=False,controller_torque_saturation_steps=self.saturation)
        finally:vision.close();self.save()

def capture_head_reference(scene,folder):
    folder.mkdir();d=scene.data();clouds=camera_cloud(scene,d,folder/'capture');data={}
    for role,part in zip(ROLES,PARTS):
        with np.load(ROOT.parents[1]/'connector_registration/assets/real_connectors'/(part+'.npz')) as z:v=z['vertices']
        center=(v.min(0)+v.max(0))/2;B=transform([0,0,-.012-float(v[:,2].max())],np.diag([-1.,-1.,1.]))@transform(center);T=scene.nominal[role]@np.linalg.inv(B)
        xyz=clouds[role];tree=cKDTree(xyz);_,ix=tree.query(xyz,k=min(96,len(xyz)));nb=xyz[ix];delta=nb-nb.mean(1,keepdims=True);cov=np.einsum('nki,nkj->nij',delta,delta)/len(ix[0]);_,V=np.linalg.eigh(cov);normals=V[:,:,0];eye=d.cam_xpos[scene.model.camera('head_rgbd').id];normals*=np.where(np.einsum('ij,ij->i',normals,eye-xyz)>=0,1.,-1.)[:,None];data[role+'_xyz']=(xyz-T[:3,3])@T[:3,:3];data[role+'_normals']=normals@T[:3,:3]
    np.savez_compressed(folder/'body_frame_observed_reference.npz',**data);np.savez_compressed(folder/'identity_reference_frame.npz',**{r+'_standard_from_body':np.eye(4) for r in ROLES});write(folder/'provenance.json',dict(source='Same Panda185 known-standard fixture depth capture procedure,nowoneX2head',no_CAD_reference_sampling=True,not_current_test_truth=True,perception_cameras=1))

def main():
    global REF
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--seeds',type=int,nargs='+',default=[4301001]);a=p.parse_args();a.output=a.output.resolve();a.output.mkdir(parents=True,exist_ok=False);scene=GraspScene(a.output/'model')
    import xml.etree.ElementTree as ET
    root=ET.fromstring(scene.xml)
    for arm,side in ARM_SIDE.items():
        T=scene.tools[side];ET.SubElement(root.find(f".//body[@name='{side}_wrist_roll_link']"),'site',name=arm+'_ee',pos=' '.join(map(str,T[:3,3])),quat=' '.join(map(str,Rotation.from_matrix(T[:3,:3]).as_quat()[[3,0,1,2]])),size='.001',rgba='0 0 0 0')
    urdf=ET.parse(__import__('x2_kinematics.model_config',fromlist=['selected_urdf']).selected_urdf(collision=True)).getroot();source=__import__('x2_kinematics.model_config',fromlist=['selected_urdf']).selected_urdf(collision=True);assets={}
    for mesh in urdf.findall('.//mesh'):
        asset=(source.parent/mesh.get('filename')).resolve();assets[asset.name]=asset.read_bytes()
    scene.xml=ET.tostring(root,encoding='unicode');(a.output/'model/scene.xml').write_text(scene.xml,encoding='utf8');scene.model=mujoco.MjModel.from_xml_string(scene.xml,assets);REF=a.output/'head_standard_reference';capture_head_reference(scene,REF)
    sources=[Path(__file__),ROOT/'tools/panda_registration_bridge.py',SOURCE/'tabletop_grasp_v190.py',SOURCE/'splayed_grasp_select_v171.py',SOURCE/'tabletop_registration_worker_v187.py',SOURCE/'visibility_geometry_v133.py',PANDA/'controllers/cartesian_impedance_controller.py',REF/'body_frame_observed_reference.npz',REF/'identity_reference_frame.npz'];hashes={str(p):digest(p) for p in sources};write(a.output/'protocol.json',dict(seeds=a.seeds,declared_before_trials=True,source_sha256=hashes,method='Original Panda definitions/6D registration;camera-specific observed standard recollected exactly as known fixture, not previous X2toy ICP/grasp labels',adaptations=['single calibrated head camera/visibility projection K','X2FK/IK/jointtorque/TCP with same15multistarts as Panda backend','single-head observed standard reference captured before trials','hoverheight+.015m insteadabsolute.46m/.15m','PDneutralized insoftware insteadmotor gainzero','X2reachable approaches: selectorvertical/6rolls,planner0-20-45deg; grip pointstill observed-cloud rearquarter,not fixedpose'],physical_caveat='Same X2 preliminary collision filtering and approximate graspboxes retained, not collision-safe transfer',truth_usage='Same original Panda bilateral-contact closure gate and truth-based hold evaluation retained; no object truth used to generate grasp pose'));rows=[]
    for seed in a.seeds:
        runner=TransferRunner(scene,a.output/f'seed{seed}',seed)
        try:r=runner.run_transfer(seed)
        except Exception as exc:
            runner.save();r=dict(success=False,error=repr(exc),traceback=traceback.format_exc(),failure_stage=runner.phase);print(r['traceback'],flush=True)
        write(runner.folder/'result.json',r);rows.append(dict(seed=seed,result=r));write(a.output/'results.json',rows);print('ACTUAL_TRANSFER',seed,r['success'],r.get('error'),flush=True)
    assert all(digest(p)==h for p,h in hashes.items());write(a.output/'completed.json',dict(trials=len(rows),successes=sum(row['result']['success'] for row in rows),protected_sources_unchanged=True))
if __name__=='__main__':main()
