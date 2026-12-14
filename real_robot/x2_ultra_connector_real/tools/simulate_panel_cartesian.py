"""50-Hz web-controller experiment; numerical model only, no ROS imports."""
import json
import os
from pathlib import Path
import sys
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
from scipy.spatial.transform import Rotation
from tests.test_joint_panel import setup,NOW,SOURCE


def main():
    e,s,p=setup('web')
    e.cfg['command_hz']=50.
    p.external_wrench=np.zeros((2,6))
    p.step(.002,NOW,SOURCE)
    s.submit(dict(op='control_mode',control_mode='cartesian',client_id='offline'),NOW)
    s.submit(dict(op='arm',client_id='offline'),NOW)
    e.step(NOW,SOURCE,lambda plan:setattr(p,'plan',plan))
    if e.control is None:raise RuntimeError(e.action_error)
    anchor={side:t.copy() for side,t in e.control.anchors.items()}
    goal=np.array([[.008,0,0],[0,-.006,0]])
    force=np.array([[1.5,0,0],[0,-1.2,0]])
    history=[]
    rotation_goal=np.deg2rad([[2.,-1.,1.],[-1.,1.,-2.]])
    for i in range(1,14001):
        seconds=i*.002;now=NOW+i*2_000_000;source=SOURCE+i*2_000_000
        if i==1000:
            s.submit(dict(op='cartesian_targets',client_id='offline',sequence=1,
                offsets={side:list(goal[j])+[0,0,0] for j,side in enumerate(('left','right'))}),now)
        if i==11000:
            s.submit(dict(op='cartesian_targets',client_id='offline',sequence=2,
                offsets={side:list(goal[j])+list(rotation_goal[j]) for j,side in enumerate(('left','right'))}),now)
        for j,side in enumerate(('left','right')):
            p.external_wrench[j,:3]=anchor[side][:3,:3] @ force[j] if 8<=seconds<15 else 0
        p.step(.002,now,source)
        if i%10==0:
            s.submit(dict(op='heartbeat',client_id='offline'),now)
            e.step(now,source,lambda plan:setattr(p,'plan',plan))
            if e.control.fault:raise RuntimeError(f'{seconds:.3f}s: {e.control.fault}')
            measured=np.array([anchor[side][:3,:3].T @ (e.control.model.pose(p.q,side)[:3,3]-anchor[side][:3,3])
                               for side in ('left','right')])
            history.append([seconds,*measured.ravel()])
    values=np.array(history)
    def mean_at(start,end):
        rows=values[(values[:,0]>=start)&(values[:,0]<=end),1:]
        return rows.mean(axis=0).reshape(2,3)
    unloaded=mean_at(7,8);loaded=mean_at(14,15);released=mean_at(21,22)
    expected=force/150.
    orientation_error=[]
    for j,side in enumerate(('left','right')):
        desired=anchor[side][:3,:3] @ Rotation.from_rotvec(rotation_goal[j]).as_matrix()
        actual=e.control.model.pose(p.q,side)[:3,:3]
        orientation_error.append(float(np.rad2deg(np.linalg.norm(Rotation.from_matrix(desired @ actual.T).as_rotvec()))))
    result=dict(control_hz=50,physics_hz=500,duration_s=28,
        final_orientation_error_deg=orientation_error,
        target_mm=(goal*1000).tolist(),before_load_mm=(unloaded*1000).tolist(),
        loaded_mm=(loaded*1000).tolist(),released_mm=(released*1000).tolist(),
        expected_deflection_mm=(expected*1000).tolist(),
        observed_deflection_mm=((loaded-unloaded)*1000).tolist(),
        initial_tracking_error_mm=float(np.max(np.linalg.norm(unloaded-goal,axis=1))*1000),
        release_tracking_error_mm=float(np.max(np.linalg.norm(released-goal,axis=1))*1000),
        compliance_error_mm=float(np.max(np.linalg.norm(loaded-unloaded-expected,axis=1))*1000),
        hardware_commands=e.motor_commands_sent,controller_fault=e.control.fault)
    result['passed']=bool(result['initial_tracking_error_mm']<2 and result['release_tracking_error_mm']<2 and result['compliance_error_mm']<2 and max(orientation_error)<.3)
    report=ROOT/'reports/panel_tuning';report.mkdir(parents=True,exist_ok=True)
    (report/'cartesian_50hz.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    np.savetxt(report/'cartesian_50hz.csv',values,delimiter=',',header='time_s,left_x,left_y,left_z,right_x,right_y,right_z',comments='')
    try:
        import matplotlib
        matplotlib.use('Agg')
        from matplotlib import pyplot as plt
        fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True,layout='constrained')
        for j,(side,axis) in enumerate((('left',0),('right',1))):
            ax=axes[j]
            ax.plot(values[:,0],values[:,1+j*3+axis]*1000,label='Measured position')
            ax.plot(values[:,0],np.where(values[:,0]>=2,goal[j,axis]*1000,0),'--',label='Target')
            ax.axvspan(8,15,color='#e9c665',alpha=.22,label='External load')
            ax.set_ylabel(side+' / '+('X' if axis==0 else 'Y')+' (mm)');ax.grid(alpha=.2);ax.legend(loc='best')
        axes[1].set_xlabel('Time (s)')
        fig.suptitle('Cartesian impedance: 50 Hz control / 500 Hz numerical integration')
        fig.savefig(report/'cartesian_50hz.png',dpi=170);plt.close(fig)
    except ImportError:
        pass
    print(json.dumps(result))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
