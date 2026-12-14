"""Read-only SDK sampling benchmark: never creates a motor publisher."""
import argparse
import json
from pathlib import Path
import sys
import threading
import time
import urllib.request

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from x2_kinematics.aimdk_bridge.dashboard import PanelEngine,PanelStore,make_server,run_robot
from x2_kinematics.aimdk_bridge.joint_panel_control import JointPanelControl
from x2_kinematics.aimdk_bridge.protocol import build_command


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=12.)
    parser.add_argument('--hz',type=float,default=50.)
    parser.add_argument('--inline',action='store_true')
    parser.add_argument('--shadow',action='store_true',help='Compute and encode hold plans, never publish them')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    cfg=json.loads((ROOT/'configs/aimdk_panel_live.json').read_text())
    cfg.update(json.loads((ROOT/'configs/joint_panel.json').read_text()))
    cfg.update(command_hz=args.hz,panel_async_wrench=not args.inline)
    flange=json.loads((ROOT/cfg['flange_config']).read_text())
    store=PanelStore('sampling-profile',False)
    engine=PanelEngine(cfg,flange,store,backend='robot',mode='observe')
    server=make_server(store,18765)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    stop=threading.Event();began=time.monotonic();values={key:[] for key in ('arm_work_ms','arm_gap_ms','source_age_ms','tick_gap_ms','tick_work_ms')}
    previous_arm=previous_tick=None
    shadow=None;shadow_plans=0;shadow_start_error=None
    if args.shadow:
        from aimdk_msgs.msg import JointCommandArray,JointCommand
    original_arm,original_step=engine.arm_feedback,engine.step
    def arm(msg,now,ros):
        nonlocal previous_arm
        started=time.monotonic_ns()
        warm=time.monotonic()-began>2.
        if warm:
            if previous_arm is not None:values['arm_gap_ms'].append((started-previous_arm)*1e-6)
            values['source_age_ms'].append((ros-(msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec))*1e-6)
        previous_arm=started
        original_arm(msg,now,ros)
        if warm:values['arm_work_ms'].append((time.monotonic_ns()-started)*1e-6)
    def step(now,ros,send):
        nonlocal previous_tick,shadow,shadow_plans,shadow_start_error
        started=time.monotonic_ns();warm=time.monotonic()-began>2.
        if warm and previous_tick is not None:values['tick_gap_ms'].append((started-previous_tick)*1e-6)
        previous_tick=started
        def forbidden(plan):raise AssertionError('Read-only benchmark attempted a motor command')
        original_step(now,ros,forbidden)
        if args.shadow and engine.sample is not None and engine.gravity is not None:
            ready=engine.waist_status(now,ros)['stationary'] and (engine.base_monitor is None or engine.base_monitor.status(now,ros)['ready'])
            if shadow is None and ready:
                try:
                    candidate=JointPanelControl(engine.model,cfg)
                    candidate.feedback(engine.sample,engine.gravity);candidate.arm(now,ros)
                    shadow=candidate;shadow_start_error=None
                except ValueError as error:shadow_start_error=str(error)
            if shadow is not None:
                shadow.feedback(engine.sample,engine.model.gravity(engine.sample.q))
                plan=shadow.step(now,ros)
                if plan is not None:
                    build_command(JointCommandArray,JointCommand,q_target=plan.target,velocity_target=plan.velocity,
                        kp=plan.kp,kd=plan.kd,extra=plan.extra,source_ns=ros,sequence=shadow_plans)
                    shadow_plans+=1
        if warm:values['tick_work_ms'].append((time.monotonic_ns()-started)*1e-6)
    engine.arm_feedback,engine.step=arm,step
    def browser_poll():
        while not stop.wait(.1):
            try:
                with urllib.request.urlopen('http://127.0.0.1:18765/api/state',timeout=.5) as f:f.read()
            except OSError:pass
    threading.Thread(target=browser_poll,daemon=True).start()
    timer=threading.Timer(args.seconds,stop.set);timer.start()
    try:run_robot(engine,stop)
    finally:
        stop.set();timer.cancel();server.shutdown();server.server_close()
    report=dict(duration_s=time.monotonic()-began,hz=args.hz,inline=args.inline,
        shadow_enabled=args.shadow,shadow_plans=shadow_plans,shadow_fault=None if shadow is None else shadow.fault,
        shadow_start_error=shadow_start_error,
        motor_commands_sent=engine.motor_commands_sent,hardware_publisher_created=engine.hardware_publisher_created,
        failures=dict(engine.failures),metrics={})
    for key,v in values.items():
        if v:report['metrics'][key]=dict(samples=len(v),mean_ms=float(np.mean(v)),p95_ms=float(np.percentile(v,95)),p99_ms=float(np.percentile(v,99)),max_ms=max(v),over_50ms=sum(x>50 for x in v))
    assert report['motor_commands_sent']==0 and not report['hardware_publisher_created']
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(report,indent=2))
    print(json.dumps(report))


if __name__=='__main__':main()
