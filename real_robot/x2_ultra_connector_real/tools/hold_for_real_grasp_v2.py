"""Capture and hold current joints with bounded gains before grasp planning.

No displacement target, retries, fault reset, or changes to configured bounds.
Existing historical faults are accepted only after explicit resolved-condition
acknowledgment and fresh continuously valid startup checks.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np
from execute_real_grasp_v1 import Panel


def run(output, resolved_waist=False, recovered_imu=False,wrist_firm=False):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    panel=Panel()
    result=dict(samples=[],requests=[],completed=False)
    client='xlq-grasp-hold-v2'
    def send(op,**values):
        message=dict(op=op,client_id=client,**values)
        # Same panel validation; gains is an existing bounded UI operation.
        if op=='joint_gains':
            import urllib.request
            if panel.token is None:
                with urllib.request.urlopen(panel.base+'/api/session',timeout=.3) as r:panel.token=json.load(r)['token']
            req=urllib.request.Request(panel.base+'/api/command',data=json.dumps(message).encode(),headers={
                'Content-Type':'application/json','Origin':panel.base,'X-Panel-Token':panel.token})
            with urllib.request.urlopen(req,timeout=.3) as r:json.load(r)
        else:panel.send(message)
        result['requests'].append(message)
    try:
        for _ in range(15):
            state=panel.state();result['samples'].append(state)
            allowed_fault=(resolved_waist and state.get('fault')=='waist_moving_arm_only_model_invalid') or (recovered_imu and state.get('fault')=='胯部 IMU 反馈过期' and state.get('base_imu',{}).get('ready'))
            if state['control_owner'] is not None or not state['can_arm'] or (state.get('fault') and not allowed_fault):
                raise ValueError('Preflight failed; no takeover')
            if state['joint_limit_violations'] or not all(x['ok'] for x in state['startup_checks']):
                raise ValueError('Fresh startup conditions failed')
            time.sleep(.2)
        initial=np.array(state['q_rad']);result['initial_q14']=initial.tolist()
        result['original_gains']=state['joint_gains']
        kp=[40,60,60,50,30,30,30] if wrist_firm else [40,40,30,30,15,12,12]
        kd=[4,6,6,5,2.5,2.5,2.5] if wrist_firm else [4,4,3,3,1.5,1.2,1.2]
        send('joint_gains',kp=kp*2,kd=kd*2)
        send('control_mode',control_mode='joint')
        time.sleep(.2)
        if panel.state()['selected_control_mode']!='joint':raise ValueError('Mode switch not acknowledged')
        send('arm')
        time.sleep(.15)
        started=time.monotonic()
        while time.monotonic()-started<3.:
            send('heartbeat');state=panel.state();result['samples'].append(state)
            if state['control_owner']!=client or state['control_state']!='armed' or state.get('fault'):
                raise ValueError('Takeover stopped: '+str(state.get('fault') or state.get('last_request_error')))
            if not state['waist_feedback']['stationary']:raise ValueError('Waist moved')
            if np.max(np.abs(np.array(state['q_rad'])-initial))>.015:raise ValueError('Current-pose hold drift exceeded 0.015rad')
            time.sleep(.05)
        result['completed']=True
    except BaseException as error:
        result['error']=repr(error)
    finally:
        state=panel.state()
        if state['control_owner']==client:
            send('hold');time.sleep(.15);state=panel.state()
        result['final']=state
        (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(dict(completed=result['completed'],error=result.get('error'),control_state=state['control_state'],fault=state['fault'])))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--waist-condition-resolved',action='store_true');p.add_argument('--imu-source-recovered',action='store_true')
    p.add_argument('--wrist-firm',action='store_true');a=p.parse_args();run(a.output,a.waist_condition_resolved,a.imu_source_recovered,a.wrist_firm)
