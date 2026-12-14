"""Offline dual-arm load comparison; never imports ROS or connects to a robot."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from x2_kinematics.aimdk_bridge.dashboard import PanelEngine, PanelStore, DemoPlant


def run_case(drag):
    cfg=json.loads((ROOT/'configs/aimdk_1_1_5.json').read_text(encoding='utf-8'))
    cfg.update(json.loads((ROOT/'configs/joint_panel.json').read_text(encoding='utf-8')))
    cfg['panel_waist_stable_duration_s']=0.
    for flag in ('actual_onboard_sdk_verified','base_assumption_confirmed','effort_feedback_semantics_confirmed'):
        cfg[flag]=True  # Simulation assumptions only; no hardware transport exists.
    flange=json.loads((ROOT/cfg['flange_config']).read_text(encoding='utf-8'))
    store=PanelStore('offline-drag-validation',True)
    engine=PanelEngine(cfg,flange,store,backend='demo',mode='web')
    plant=DemoPlant(engine);plant.external_wrench=np.zeros((2,6))
    origin_ns,source_ns=10_000_000_000,1_800_000_000_000_000_000
    dt=.02;trace=[];initial=captured=None
    for i in range(451):
        t=i*dt;now=origin_ns+i*20_000_000;source=source_ns+i*20_000_000
        plant.external_wrench[:]=0
        if 3. <= t < 3.8:plant.external_wrench[:,:3]=[[.8,0,0],[0,-.8,0]]
        plant.step(dt,now,source)
        if i==0:
            store.submit(dict(op='control_mode',control_mode='cartesian',client_id='sim'),now)
            store.submit(dict(op='arm',client_id='sim'),now)
        else:store.submit(dict(op='heartbeat',client_id='sim'),now)
        if i==125 and drag:store.submit(dict(op='drag_mode',enabled=True,client_id='sim'),now)
        if i==190:
            captured=np.array([engine.control.model.pose(plant.q,s)[:3,3] for s in ('left','right')])
            if drag:store.submit(dict(op='drag_mode',enabled=False,client_id='sim'),now)
        engine.step(now,source,lambda plan:setattr(plant,'plan',plan))
        assert engine.control.fault is None,engine.control.fault
        assert engine.action_error is None,engine.action_error
        points=np.array([engine.control.model.pose(plant.q,s)[:3,3] for s in ('left','right')])
        if initial is None:initial=points.copy()
        trace.append(dict(t_s=t,xyz_m=points.tolist(),displacement_mm=(np.linalg.norm(points-initial,axis=1)*1000).tolist(),
                          extra_torque_Nm=plant.plan.extra.tolist(),drag=engine.control.drag_enabled))
    assert captured is not None
    return dict(trace=trace,load_end_displacement_mm=trace[190]['displacement_mm'],
                final_error_from_release_mm=(np.linalg.norm(points-captured,axis=1)*1000).tolist(),
                motor_commands_sent=engine.motor_commands_sent,fault=engine.control.fault)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'reports/drag_mode_local')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    normal,drag=run_case(False),run_case(True)
    assert all(d>n for d,n in zip(drag['load_end_displacement_mm'],normal['load_end_displacement_mm']))
    assert max(drag['final_error_from_release_mm'])<2.
    assert normal['motor_commands_sent']==drag['motor_commands_sent']==0
    report=dict(simulation_only=True,rate_hz=50,load_N=[[.8,0,0],[0,-.8,0]],
                load_interval_s=[3.,3.8],drag_enabled_s=2.5,drag_disabled_s=3.8,
                impedance=normal,drag=drag,
                limits='Matched model; no contact/friction uncertainty or suspended-base dynamics. Not a real-robot validation.')
    (args.output/'simulation.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(11,3.5),sharey=True)
    for j,ax in enumerate(axes):
        for case,label,color in ((normal,'Impedance','#879f95'),(drag,'Drag, then hold current pose','#196c58')):
            ax.plot([r['t_s'] for r in case['trace']],[r['displacement_mm'][j] for r in case['trace']],label=label,color=color)
        ax.axvspan(3.,3.8,color='#f3d997',alpha=.4,label='0.8 N external load')
        ax.axvline(3.8,color='#b89b62',linestyle='--',linewidth=1)
        ax.set(title=('Left arm','Right arm')[j],xlabel='Time (s)');ax.grid(alpha=.15)
    axes[0].set_ylabel('Distance from original pose (mm)');axes[1].legend(fontsize=8)
    fig.suptitle('Numerical model only - drag ends at t = 3.8 s; new target is the release pose',fontsize=10)
    fig.tight_layout();fig.savefig(args.output/'drag-comparison.png',dpi=150);plt.close(fig)
    print(json.dumps({name:{k:v for k,v in case.items() if k!='trace'} for name,case in [('impedance',normal),('drag',drag)]}))


if __name__=='__main__':main()
