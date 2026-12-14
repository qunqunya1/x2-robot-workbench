"""Offline tabletop and grasp-TCP reachability, no robot interface."""
import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from scipy.spatial.transform import Rotation
from x2_kinematics.core import ArmKinematics,IKOptions
from x2_kinematics.model_config import selected_urdf
from x2_kinematics.__main__ import DEMO_Q
ROOT=Path(__file__).resolve().parents[1]
cfg=json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf8'))
tools={s:np.array(cfg['wrist_from_sensor'][s])@np.array([[1,0,0,0],[0,1,0,0],[0,0,1,.145],[0,0,0,1]]) for s in ('left','right')}
arms={s:ArmKinematics(selected_urdf(),s,tip_from_tcp=tools[s]) for s in tools}
options=IKOptions(max_seed_change_rad=6.,max_iterations=160,position_tolerance_m=3e-5,orientation_tolerance_rad=3e-4)
rows=[]
for height in (.76,.82,.72,.70):
 for x in (.36,.40,.32):
  row=dict(table_height_m=height,world_top_z=height-.73,x=x,solutions={})
  for side,sign in (('left',1),('right',-1)):
   target=np.eye(4);target[:3,:3]=np.array([[0,sign,0],[sign,0,0],[0,0,-1]]);target[:3,3]=[x,sign*.13,height-.73+.012-.15507065]
   for yaw in (0.,np.pi,np.pi/4,-np.pi/4,np.pi/2,-np.pi/2,3*np.pi/4,-3*np.pi/4):
    target[:3,:3]=Rotation.from_euler('z',yaw).as_matrix()@np.array([[0,sign,0],[sign,0,0],[0,0,-1]])
    result=arms[side].ik(target,DEMO_Q[side],options)
    if result.success:
     q=result.q_rad.copy();seq=[]
     for dz in (.035,.060):
      hover=target.copy();hover[2,3]+=dz;r=arms[side].ik(hover,q,options);seq.append(dict(dz=dz,success=r.success,q=r.q_rad.tolist(),position_error_m=r.position_error_m));q=r.q_rad
     if all(h['success'] for h in seq):
      row['solutions'][side]=dict(q=result.q_rad.tolist(),target_torso=target.tolist(),hover=seq,yaw=yaw);break
  rows.append(row);print('REACH',height,x,list(row['solutions']),flush=True)
  if len(row['solutions'])==2 and all(all(h['success'] for h in v['hover']) for v in row['solutions'].values()):
   out=ROOT/'reports/connector_grasp_development_v1/reachability.json';out.write_text(json.dumps(dict(selected=row,candidates=rows,tools={s:t.tolist() for s,t in tools.items()},scope='Numerical IK only, not collision-free motion'),indent=2),encoding='utf8');sys.exit(0)
raise RuntimeError('No paired tabletop target solved')
