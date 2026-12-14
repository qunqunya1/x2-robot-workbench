"""Authorized empty-hand interface test: capture pose, then lift ONE arm <=1mm.

Uses the existing controller's checks, gains, velocity and torque limits. No
grasp approach, gain changes, reference resets or automatic retries are allowed.
"""
import argparse
import json
from pathlib import Path
import time
import urllib.request

import numpy as np
from scipy.spatial.transform import Rotation

CLIENT = 'xlq-bounded-cartesian-test'
OPS = {'arm','heartbeat','cartesian_targets','hold'}


class Panel:
    def __init__(self): self.base='http://127.0.0.1:8765';self.token=None
    def state(self):
        with urllib.request.urlopen(self.base+'/api/state',timeout=.3) as response:return json.load(response)
    def send(self,message):
        if message.get('op') not in OPS:raise ValueError('Unsupported test operation')
        if self.token is None:
            with urllib.request.urlopen(self.base+'/api/session',timeout=.3) as response:self.token=json.load(response)['token']
        request=urllib.request.Request(self.base+'/api/command',data=json.dumps(message).encode(),
            headers={'Content-Type':'application/json','Origin':self.base,'X-Panel-Token':self.token})
        with urllib.request.urlopen(request,timeout=.3) as response:return json.load(response)


def poses(state):
    if not state.get('cartesian_pose',{}).get('fresh',False):raise ValueError('Flange feedback stale')
    return {s:np.asarray(state['cartesian_pose']['arms'][s]['actual']['torso_from_flange'],float)
            for s in ('left','right')}


def run(panel, expected_instance, side, step_mm=1., execute=False):
    if side not in ('left','right') or not 0 < step_mm <= 1:raise ValueError('Only positive torso-Z steps <=1 mm are permitted')
    initial=panel.state()
    if initial.get('instance_id')!=expected_instance:raise ValueError('Panel instance changed')
    if initial.get('control_owner') is not None:raise ValueError('Another client owns control')
    if not initial.get('can_arm'):raise ValueError('Existing startup checks reject takeover: '+str([c for c in initial.get('startup_checks',[]) if not c['ok']]))
    if initial.get('selected_control_mode')!='cartesian':raise ValueError('Select Cartesian mode first; test will not change modes')
    if not initial.get('waist_feedback',{}).get('stationary',False):raise ValueError('Waist is moving')
    stiffness=np.asarray(initial['cartesian']['stiffness'],float)
    if stiffness.shape!=(2,6) or not np.all(stiffness[:,:3]==2500.):raise ValueError('This probe requires verified XYZ stiffness 2500 on both arms')
    start=poses(initial)
    result=dict(executed=False,instance_id=expected_instance,side=side,step_mm=step_mm,
        samples=[],requests=[],arm_fault_before=initial.get('fault'),
        stiffness=initial['cartesian']['stiffness'],damping=initial['cartesian']['damping'],
        initial_poses={s:T.tolist() for s,T in start.items()},
        scope='Empty-hand <=1mm upward controller check, NOT a grasp trial')
    if not execute:return result
    def send(op,**kwargs):
        message=dict(op=op,client_id=CLIENT,**kwargs)
        panel.send(message);result['requests'].append(message)
    def sample():
        state=panel.state()
        result['last_observed_status']={k:state.get(k) for k in ('control_owner','control_state','fault','last_request_error','feedback_age_ms','timing')}
        if state.get('instance_id')!=expected_instance:raise ValueError('Panel restarted')
        if state.get('control_owner')!=CLIENT or state.get('control_state')!='armed':raise ValueError('Controller ownership lost or controller stopped')
        if state.get('fault') or state.get('last_request_error'):raise ValueError('Controller fault/error: '+str(state.get('fault') or state.get('last_request_error')))
        actual=poses(state)
        for arm in actual:
            if not np.isfinite(actual[arm]).all():raise ValueError('Nonfinite measured pose')
            if np.linalg.norm(actual[arm][:3,3]-start[arm][:3,3])>.004:raise ValueError('Actual displacement exceeded 4mm test boundary')
            if Rotation.from_matrix(actual[arm][:3,:3]@start[arm][:3,:3].T).magnitude()>np.deg2rad(2):raise ValueError('Actual rotation exceeded 2 degree boundary')
        live=state.get('cartesian',{}).get('live') or {}
        diagnostic=live.get('diagnostics') or {}
        result['samples'].append(dict(elapsed_s=time.monotonic()-began,
            positions={s:T[:3,3].tolist() for s,T in actual.items()},fault=state.get('fault'),
            target_positions={s:state['cartesian_pose']['arms'][s]['target']['torso_from_flange'] for s in ('left','right')},
            feedback_age_ms=state.get('feedback_age_ms'),source_age_ms=state['cartesian_pose'].get('source_age_ms'),
            pose_source_ns=state['cartesian_pose'].get('source_ns'),
            task_torque_Nm=diagnostic.get('task_torque_Nm'),wrench_desired_axes=diagnostic.get('wrench_desired_axes'),
            position_error_desired_axes=diagnostic.get('error_desired_axes'),
            task_saturated=diagnostic.get('task_saturated'),joint_saturated=diagnostic.get('joint_saturated'),
            q_rad=state.get('q_rad')))
        return state,actual
    began=time.monotonic()
    try:
        send('arm');result['executed']=True
        deadline=time.monotonic()+.35
        while True:
            time.sleep(.02);state=panel.state()
            if state.get('control_owner')==CLIENT and state.get('control_state')=='armed':break
            if time.monotonic()>deadline:raise ValueError('Takeover was not acknowledged')
        ramp_started=time.monotonic()
        while time.monotonic()-ramp_started<2.2:
            send('heartbeat');state,actual=sample();time.sleep(.05)
        live=state['cartesian']['live']
        if live.get('drag_enabled'):raise ValueError('Drag mode must be off')
        anchor=np.asarray(state['cartesian_pose']['arms'][side]['target']['torso_from_flange'],float)
        values={s:[0.]*6 for s in ('left','right')}
        values[side][:3]=(anchor[:3,:3].T@np.array([0.,0.,step_mm*.001])).tolist()
        send('cartesian_targets',offsets=values,sequence=time.time_ns(),reference=f"{live['started_ns']}:{live['reference_generation']}")
        moved=time.monotonic()
        while time.monotonic()-moved<.8:
            send('heartbeat');state,actual=sample();time.sleep(.05)
        delta=actual[side][:3,3]-start[side][:3,3]
        result.update(completed_without_fault=True,actual_displacement_mm=(delta*1000).tolist(),
            target_error_mm=float(np.linalg.norm(delta-np.array([0.,0.,step_mm*.001]))*1000),
            movement_verified=bool(delta[2]>.0002 and np.linalg.norm(delta-np.array([0.,0.,step_mm*.001]))<.001))
    except Exception as error:
        result.update(completed_without_fault=False,error=repr(error))
    finally:
        try:
            current=panel.state()
            if current.get('control_owner')==CLIENT:
                send('hold')
                release_deadline=time.monotonic()+.25
                while time.monotonic()<release_deadline:
                    time.sleep(.02);current=panel.state()
                    if current.get('control_owner')!=CLIENT:break
            result['final_panel_state']=dict(control_state=current.get('control_state'),fault=current.get('fault'))
            result['ownership_released']=current.get('control_owner')!=CLIENT
        except Exception as error:
            result['hold_request_error']=repr(error)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--expected-instance',required=True)
    p.add_argument('--side',choices=('left','right'),required=True)
    p.add_argument('--step-mm',type=float,default=1.)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open('x',encoding='utf-8') as stream:json.dump(dict(status='starting',execute_requested=a.execute),stream)
    try:result=run(Panel(),a.expected_instance,a.side,a.step_mm,a.execute)
    except Exception as error:result=dict(executed=False,error=repr(error))
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ('samples','requests')},ensure_ascii=False))


if __name__=='__main__':main()
