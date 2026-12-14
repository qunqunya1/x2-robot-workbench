"""Actual planned grasp, through existing panel control/feedback/limits only.

Approach, optional Cartesian refinement, and grasp use cached observed targets.
Default is dry-run. No automatic retries, gain edits, bound changes or resets.
"""
import argparse,json,subprocess,time,urllib.request,urllib.error
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

CLIENT='xlq-real-grasp-v1'
OPS={'control_mode','arm','heartbeat','targets','cartesian_targets','gripper_target','hold'}
ARRIVAL_POSITION_TOLERANCE_M=.010
ARRIVAL_ORIENTATION_TOLERANCE_RAD=np.deg2rad(10.)


class Panel:
    def __init__(self):self.base='http://127.0.0.1:8765';self.token=None
    def state(self):
        with urllib.request.urlopen(self.base+'/api/state',timeout=.3) as response:return json.load(response)
    def send(self,message):
        if message.get('op') not in OPS:raise ValueError('Unsupported grasp operation')
        if self.token is None:
            with urllib.request.urlopen(self.base+'/api/session',timeout=.3) as response:self.token=json.load(response)['token']
        request=urllib.request.Request(self.base+'/api/command',data=json.dumps(message).encode(),headers={
            'Content-Type':'application/json','Origin':self.base,'X-Panel-Token':self.token})
        try:
            with urllib.request.urlopen(request,timeout=.3) as response:return json.load(response)
        except urllib.error.HTTPError as error:
            detail=error.read(8192).decode('utf8',errors='replace')
            raise RuntimeError(f'HTTP {error.code} for {message["op"]}: {detail}') from error


def actual_pose(state,side):
    if not state.get('cartesian_pose',{}).get('fresh'):raise ValueError('Flange feedback stale')
    return np.array(state['cartesian_pose']['arms'][side]['actual']['torso_from_flange'])


def offset(anchor,target):
    return np.r_[anchor[:3,:3].T@(target[:3,3]-anchor[:3,3]),Rotation.from_matrix(anchor[:3,:3].T@target[:3,:3]).as_rotvec()]


def run(plan,phase,output,execute=False,estimated_force_diagnostic_only=False,collision_scene=None,abort_file=None):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    panel=Panel();initial=panel.state();side=plan['side'];sequence=time.time_ns()
    if initial['instance_id']!=plan['instance_id'] or initial['control_owner'] is not None:raise ValueError('Wrong backend or another owner')
    if initial.get('fault') or not initial['can_arm']:raise ValueError('Existing controller not ready: '+str(initial.get('fault')))
    for key,default in (('stiffness',[1000,1000,1000,2,2,2]),('damping',[20,20,20,.25,.25,.25])):
        expected=np.asarray(plan.get('expected_cartesian_'+key,[default]*2),float)
        actual=np.asarray(initial['cartesian'][key],float)
        if expected.shape!=(2,6) or actual.shape!=(2,6) or not np.isfinite(expected).all() or not np.isfinite(actual).all():
            raise ValueError('Invalid planned Cartesian '+key)
        if not np.allclose(actual,expected,atol=1e-9,rtol=0):
            raise ValueError('Cartesian '+key+' changed after planning; regenerate plan')
    if not initial.get('waist_feedback',{}).get('stationary'):raise ValueError('Waist not stationary')
    initial_q=np.array(initial['q_rad']);expected=np.array(plan['initial_q14'])
    geometry=None
    if collision_scene is not None:
        from live_grasp_geometry import LiveGraspGeometry
        geometry=LiveGraspGeometry(collision_scene,side,initial['joint_names']);geometry.measured(initial_q)
    if phase=='refine' and geometry is None:raise ValueError('Cartesian pregrasp refinement requires live collision geometry')
    if phase=='approach' and np.max(np.abs(initial_q-expected))>.015:raise ValueError('Robot moved after planning; regenerate path')
    Tcontrol_grip=np.eye(4);Tcontrol_grip[2,3]=.145
    if phase=='grasp':
        current=actual_pose(initial,side)@Tcontrol_grip;pre=np.array(plan['T_torso_pregrasp'])
        if Rotation.from_matrix(current[:3,:3]@pre[:3,:3].T).magnitude()>ARRIVAL_ORIENTATION_TOLERANCE_RAD:
            raise ValueError('Actual pregrasp orientation outside10deg')
    result=dict(phase=phase,role=plan['role'],side=side,executed=False,requests=[],samples=[],
        object_grasp_success=None,grasp_tcp_source='User accepted145mm',initial_q14=initial_q.tolist(),
        estimated_force_mode='diagnostic_only_user_requested' if estimated_force_diagnostic_only else 'trial_limit_5N')
    result['path_supervision']='measured_and_swept_geometry_4mm_original_planning_clearance' if geometry else 'joint_line_corridor_0.007rad'
    result['arrival_criteria']=dict(position_tolerance_mm=10.,orientation_tolerance_deg=10.,
        settle_duration_s=.3,reference_must_reach_command=True,position_frame='control flange',
        position_check_phases=['refine','grasp'])
    def save():
        (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
    save()
    if not execute:return result
    def send(op,**values):
        nonlocal sequence
        sequence+=1;message=dict(op=op,client_id=CLIENT,**values)
        if op in ('targets','cartesian_targets','gripper_target'):message['sequence']=sequence
        panel.send(message);result['requests'].append(message)
    began=time.monotonic();last_print=[began]
    def sample(owned=True,force_limit=5.):
        if (output/'ABORT').exists() or (abort_file is not None and Path(abort_file).exists()):raise ValueError('Abort flag received')
        state=panel.state()
        result['last_state']=state
        if state['instance_id']!=plan['instance_id']:raise ValueError('Backend restarted')
        if owned and (state['control_owner']!=CLIENT or state['control_state']!='armed'):raise ValueError('Control stopped: '+str(state.get('fault') or state.get('last_request_error')))
        if state.get('fault') or state.get('last_request_error'):raise ValueError(str(state.get('fault') or state.get('last_request_error')))
        waist=state.get('waist_feedback',{})
        # The backend already stops for waist motion invalidating its model.
        # A display-only settling timer must not add another runtime stop.
        if not waist.get('valid') or not waist.get('fresh'):
            raise ValueError('Waist feedback invalid/stale: '+str(waist))
        if plan.get('scene_waist_q') is not None and np.max(np.abs(np.array(state['waist_feedback']['q_rad'])-plan['scene_waist_q']))>.002:
            raise ValueError('Waist pose changed from collision scene; recapture required')
        if geometry is not None:
            geometry.measured(state['q_rad']);result['geometry_queries']=geometry.queries
        pose=actual_pose(state,side)
        wrench=(state.get('wrench') or {}).get('arms',{}).get(side,{})
        if not estimated_force_diagnostic_only and wrench.get('valid') and np.linalg.norm(wrench['wrench'][:3])>force_limit:raise ValueError('Estimated arm force above grasp trial limit')
        result['samples'].append(dict(elapsed_s=time.monotonic()-began,q_rad=state['q_rad'],control_state=state['control_state'],
            pose=pose.tolist(),feedback_age_ms=state.get('feedback_age_ms'),source_age_ms=state['cartesian_pose'].get('source_age_ms'),
            wrench=wrench,gripper=state['grippers']['sides'][side],fault=state.get('fault'),waist=state.get('waist_feedback')))
        if time.monotonic()-last_print[0]>1.:
            print(json.dumps(dict(phase=result.get('subphase',phase),elapsed_s=round(time.monotonic()-began,1))),flush=True);last_print[0]=time.monotonic();save()
        return state
    def controlled_wait(seconds):
        until=time.monotonic()+seconds;state=None
        while time.monotonic()<until:
            send('heartbeat');state=sample();time.sleep(.05)
        return state
    try:
        send('control_mode',control_mode='joint' if phase=='approach' else 'cartesian')
        deadline=time.monotonic()+1.
        while panel.state()['selected_control_mode']!=('joint' if phase=='approach' else 'cartesian'):
            if time.monotonic()>deadline:raise ValueError('Mode switch not acknowledged')
            time.sleep(.02)
        send('arm');result['executed']=True
        deadline=time.monotonic()+.5
        while panel.state()['control_owner']!=CLIENT:
            if time.monotonic()>deadline:raise ValueError('Takeover not acknowledged')
            time.sleep(.02)
        result['subphase']='capture_current_pose';state=controlled_wait(2.2)
        if phase=='approach':
            sl=slice(0,7) if side=='left' else slice(7,14);path=np.array(plan['path']);target14=initial_q.copy()
            result['subphase']='planned_joint_approach'
            for a,b in zip(path[:-1],path[1:]):
                duration=max(2.,float(np.max(np.abs(b-a)))*1.875/.05);started=time.monotonic()
                while True:
                    # Refresh the lease around geometry/network work rather
                    # than relying only on the next target message to renew it.
                    send('heartbeat')
                    fraction=min(1.,(time.monotonic()-started)/duration);u=fraction**3*(10+fraction*(-15+6*fraction));target14[sl]=a+(b-a)*u
                    if geometry is not None:
                        state=sample();measured=np.array(state['q_rad'])
                        geometry.swept(measured,target14)
                    send('heartbeat')
                    send('targets',q_rad=target14.tolist());state=sample()
                    q=np.array(state['q_rad'])[sl];v=b-a;t=float(np.clip((q-a)@v/max(v@v,1e-12),0,1))
                    if geometry is None and np.max(np.abs(q-(a+t*v)))>.007:raise ValueError('Measured joints left checked path corridor (0.007rad)')
                    other=slice(7,14) if side=='left' else slice(0,7)
                    if geometry is None and np.max(np.abs(np.array(state['q_rad'])[other]-initial_q[other]))>.01:raise ValueError('Holding arm moved outside trial tolerance')
                    if fraction>=1:break
                    time.sleep(.05)
            state=controlled_wait(2.)
            reached=actual_pose(state,side)@Tcontrol_grip;target=np.array(plan['T_torso_pregrasp'])
            ep=float(np.linalg.norm(reached[:3,3]-target[:3,3]));er=float(Rotation.from_matrix(reached[:3,:3]@target[:3,:3].T).magnitude())
            result.update(pregrasp_position_error_mm=ep*1000,pregrasp_angle_error_deg=float(np.degrees(er)))
            if er>ARRIVAL_ORIENTATION_TOLERANCE_RAD:raise ValueError('Actual pregrasp orientation outside10deg')
            result['approach_reached']=True
        else:
            live=state['cartesian']['live'];reference=f"{live['started_ns']}:{live['reference_generation']}"
            # New arm() captured these backend anchors. Measurements can drift
            # during the handoff; offsets must use the same anchors as the backend.
            anchors={s:np.array(live['target_poses'][s],float) for s in ('left','right')}
            def move_control(target,label):
                values={s:[0.]*6 for s in ('left','right')};values[side]=offset(anchors[side],target).tolist()
                if np.any(np.abs(values[side][:3])>state['cartesian']['offset_limit_m']) or np.any(np.abs(values[side][3:])>state['cartesian']['rotation_limit_rad']):raise ValueError('Grasp target exceeds existing Cartesian range')
                result['subphase']=label;send('cartesian_targets',offsets=values,reference=reference)
                deadline=time.monotonic()+7.;settled=None
                while True:
                    send('heartbeat');s=sample(force_limit=5.);pose=actual_pose(s,side)
                    ep=np.linalg.norm(pose[:3,3]-target[:3,3]);er=Rotation.from_matrix(pose[:3,:3]@target[:3,:3].T).magnitude()
                    commanded=np.array(s['cartesian']['live']['target_poses'][side],float)
                    reference_done=(np.linalg.norm(commanded[:3,3]-target[:3,3])<=1e-6 and
                        Rotation.from_matrix(commanded[:3,:3]@target[:3,:3].T).magnitude()<=1e-5)
                    if reference_done and ep<=ARRIVAL_POSITION_TOLERANCE_M+1e-12 and er<=ARRIVAL_ORIENTATION_TOLERANCE_RAD+1e-12:
                        if settled is None:settled=time.monotonic()
                        if time.monotonic()-settled>.3:return s
                    else:settled=None
                    if time.monotonic()>deadline:raise ValueError('Cartesian grasp phase tracking timeout: '+label)
                    time.sleep(.05)
            if phase=='refine':
                pregrasp=np.array(plan['T_torso_pregrasp'])
                move_control(pregrasp@np.linalg.inv(Tcontrol_grip),'refine_cached_pregrasp')
                reached=actual_pose(panel.state(),side)@Tcontrol_grip
                result['pregrasp_position_error_mm']=float(np.linalg.norm(reached[:3,3]-pregrasp[:3,3])*1000)
                result['pregrasp_angle_error_deg']=float(np.degrees(Rotation.from_matrix(reached[:3,:3]@pregrasp[:3,:3].T).magnitude()))
                result['approach_reached']=True;result['execution_completed']=True
                return result
            result['subphase']='open_gripper';send('gripper_target',side=side,opening=1.)
            deadline=time.monotonic()+4.
            while True:
                send('heartbeat');s=sample();hand=s['grippers']['sides'][side]
                if hand.get('ready') and hand['position']>.95:break
                if time.monotonic()>deadline:raise ValueError('Gripper opening not confirmed')
                time.sleep(.05)
            grasp=np.array(plan['T_torso_grasp']);move_control(grasp@np.linalg.inv(Tcontrol_grip),'descend_to_observed_grasp')
            result['subphase']='close_gripper';send('gripper_target',side=side,opening=0.);state=controlled_wait(1.5)
            hand=state['grippers']['sides'][side]
            if not hand.get('ready') or hand['faultcode']!=0:raise ValueError('Gripper feedback invalid after closure')
            result['closure_feedback']=hand
            lift=grasp.copy();lift[:3,3]+=np.array(plan['table_normal_torso'])*.005
            move_control(lift@np.linalg.inv(Tcontrol_grip),'lift_5mm');controlled_wait(2.)
            result['lift_motion_completed']=True;result['object_grasp_success']=None
            result['visual_verification_required']=True
        result['execution_completed']=True
    except BaseException as error:
        result.update(execution_completed=False,error=repr(error));print(json.dumps(dict(stopped=repr(error))),flush=True)
    finally:
        try:
            state=panel.state()
            if state['control_owner']==CLIENT:
                send('hold');deadline=time.monotonic()+.3
                while time.monotonic()<deadline:
                    time.sleep(.02);state=panel.state()
                    if state['control_owner']!=CLIENT:break
            result['final_control_state']={k:state.get(k) for k in ('control_owner','control_state','fault','motor_commands_sent')}
        except Exception as error:result['exit_error']=repr(error)
        save()
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--plan',type=Path,required=True);p.add_argument('--phase',choices=('approach','refine','grasp'),required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--execute',action='store_true')
    p.add_argument('--estimated-force-diagnostic-only',action='store_true',help='Explicitly requested use of uncalibrated force for recording only')
    p.add_argument('--collision-scene',type=Path,help='Use actual/swept configuration collision supervision for approach')
    a=p.parse_args();result=run(json.loads(a.plan.read_text()),a.phase,a.output,a.execute,a.estimated_force_diagnostic_only,a.collision_scene)
    print(json.dumps({k:v for k,v in result.items() if k not in ('samples','requests','initial_q14','last_state')},ensure_ascii=False))
