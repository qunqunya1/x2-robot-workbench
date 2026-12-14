"""Explicitly authorized small robot test through the deployed loopback panel.

No SSH credentials are used. Captures the current pose, tests one 0.3-degree
wrist target, and requests hold on completion or on a rejected command.
"""
import argparse
import json
import math
from pathlib import Path
import time
import urllib.request


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',action='store_true')
    args=parser.parse_args()
    if not args.run:parser.error('--run is required for this physical test')
    url='http://127.0.0.1:8765'
    client='onboard-tuning-smoke-r1'
    def get(path):
        with urllib.request.urlopen(url+path,timeout=3) as r:return json.load(r)
    initial=get('/api/state')
    assert initial['backend']=='robot' and initial['instance_id']=='panel-tuning-20261030-r1'
    assert initial['control_owner'] is None and initial['control_state'] in ('idle','holding')
    token=get('/api/session')['token']
    def send(op,**fields):
        request=urllib.request.Request(url+'/api/command',
            data=json.dumps(dict(op=op,client_id=client,**fields)).encode(),method='POST',
            headers={'Origin':url,'Content-Type':'application/json','X-Panel-Token':token})
        with urllib.request.urlopen(request,timeout=3) as r:
            if r.status!=202:raise RuntimeError('Request not accepted')
    records=[]
    def wait(seconds,require_armed=False):
        deadline=time.monotonic()+seconds
        last_heartbeat=0
        state=None
        while time.monotonic()<deadline:
            state=get('/api/state')
            if state.get('fault'):raise RuntimeError(state['fault'])
            if state.get('last_request_error'):raise RuntimeError(state['last_request_error'])
            if require_armed and state['control_state']!='armed':raise RuntimeError('Control is no longer armed')
            if state['control_owner']==client and time.monotonic()-last_heartbeat>.08:
                send('heartbeat');last_heartbeat=time.monotonic()
            records.append({key:state.get(key) for key in ('q_rad','goal_rad','control_state','fault','error','motor_commands_sent','gripper_commands_sent','timing')})
            time.sleep(.04)
        return state
    report={'initial':initial,'test':'current opening / effort 20%-22%-20%; capture pose; left wrist roll +0.3 deg and return'}
    old_kp=list(initial['joint_gains']['kp_target']);old_kd=list(initial['joint_gains']['kd_target'])
    armed=False
    try:
        opening=initial['grippers']['sides']['left']['position']
        send('gripper_target',side='left',opening=opening,effort=.22,sequence=1)
        state=wait(.35)
        if state.get('gripper_error'):raise RuntimeError(state['gripper_error'])
        assert state['gripper_drives']['left']['effort']==.22
        send('gripper_target',side='left',opening=opening,effort=.2,sequence=2)
        state=wait(.4)
        report['gripper_effort_transport_verified']=state['gripper_commands_sent']>=2
        assert state['can_arm']
        send('arm')
        state=wait(.35)
        assert state['control_owner']==client and state['control_state']=='armed'
        armed=True
        q0=list(state['q_rad'])
        report['captured_q_rad']=q0
        kp=old_kp.copy();kp[6]+=.2
        send('joint_gains',kp=kp,kd=old_kd)
        state=wait(.35,True)
        report['pd_applied']=state['joint_gains']['kp_actual'][6]
        target=q0.copy();target[6]+=math.radians(.3)
        send('targets',q_rad=target,sequence=1)
        state=wait(1.6,True)
        report['wrist_displacement_deg']=math.degrees(state['q_rad'][6]-q0[6])
        send('targets',q_rad=q0,sequence=2)
        state=wait(1.3,True)
        report['return_error_deg']=math.degrees(state['q_rad'][6]-q0[6])
        send('joint_gains',kp=old_kp,kd=old_kd)
        state=wait(.2,True)
        send('hold')
        state=wait(.2)
        report.update(passed=True,final=state)
    except Exception as error:
        report.update(passed=False,error=str(error))
        state=get('/api/state')
        if state.get('control_owner')==client:
            try:send('hold')
            except Exception:pass
        report['final']=get('/api/state')
    finally:
        report['records']=records
        folder=Path(__file__).resolve().parents[1]/'reports/panel_tuning/onboard_r1'
        folder.mkdir(parents=True,exist_ok=True)
        (folder/'physical-smoke.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({key:report.get(key) for key in ('passed','error','gripper_effort_transport_verified','pd_applied','wrist_displacement_deg','return_error_deg')},ensure_ascii=False))
    state=report['final']
    print(json.dumps({key:state.get(key) for key in ('control_state','control_owner','fault','error','motor_commands_sent','gripper_commands_sent')},ensure_ascii=False))
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
