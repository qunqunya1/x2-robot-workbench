"""One initial RGB-D observation, then automatic sequential dual-arm grasp.

Run with the Pinocchio/MuJoCo Python. YOLO runs in the existing perception
Python. No fault resets, gain edits, motion retries, or vision after caching.
Default prepares targets only; --execute sends actual robot commands.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time
import uuid

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def write(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2,
        default=lambda v: v.tolist()), encoding='utf8')


def ready(state):
    if state.get('control_owner') is not None or state.get('fault') or not state.get('can_arm'):
        raise ValueError('Controller not ready; no automatic fault reset: '+str(state.get('fault')))


def capture_once(output, host):
    # All remote writes remain inside the user's own xlq project directory.
    receipt = subprocess.run(['ssh', host, 'podman inspect --format '+shlex.quote(
        '{{index .Config.Labels "dev.owner"}}:{{.State.Running}}')+' x2-xlq-dev'],
        check=True, stdout=subprocess.PIPE, text=True)
    if receipt.stdout.strip() != 'xlq:true':
        raise ValueError('Own xlq container ownership/running verification failed')
    relative = 'reports/one_shot_'+uuid.uuid4().hex+'/initial_capture'
    remote = '/workspace/projects/x2_grasp_transfer_20261031_v2/'+relative
    script = 'source /workspace/container/env.sh; export PYTHONPATH='+shlex.quote(
        '/workspace/projects/x2_grasp_transfer_20261031_v2/programs/x2_ultra_connector_real')+':$PYTHONPATH; exec taskset -c 4 /home/dev/miniconda3/envs/xlq-arm-115/bin/python -m x2_kinematics.aimdk_bridge.grasp_rgbd_capture --output '+shlex.quote(remote)+' --rgb-info-topic /aima/hal/sensor/rgbd_head_front/rgb_camera_info --depth-info-topic /aima/hal/sensor/rgbd_head_front/depth_camera_info --include-joints --timeout-s 15'
    subprocess.run(['ssh', host, 'podman exec x2-xlq-dev bash -c '+shlex.quote(script)], check=True)
    local = output/'onboard';local.mkdir()
    subprocess.run(['scp', '-r', host+':/home/agi/xlq-dev/projects/x2_grasp_transfer_20261031_v2/'+relative, str(local)], check=True)
    return local/'initial_capture'


def prepare_once(capture, output, args):
    from analyze_real_grasp_frame import analyze
    from prepare_direct_grasp_v1 import prepare
    from plan_table_aligned_grasp_v1 import plan
    subprocess.run([str(args.perception_python), '-B', str(ROOT/'tools/detect_real_grasp_capture.py'),
        '--capture', str(capture), '--model', str(args.model), '--output', str(output/'detections.json'),
        '--imgsz', '960'], check=True)
    packet=json.loads((output/'detections.json').read_text(encoding='utf8'))
    detections=packet['detections']
    if sorted(d['label'] for d in detections)!=['plug','socket']:
        raise ValueError('One plug and one socket are required in the initial observation')
    if args.paper_roi is None:
        meta=json.loads((capture/'metadata.json').read_text(encoding='utf8'))
        boxes=np.array([d['xyxy'] for d in detections]);lower=np.maximum(boxes[:,:2].min(0)-60,0)
        upper=np.minimum(boxes[:,2:].max(0)+60,[meta['rgb']['width']-1,meta['rgb']['height']-1])
        x0,y0=lower;x1,y1=upper;roi=[[x0,y0],[x1,y0],[x1,y1],[x0,y1]]
    else:roi=np.array(args.paper_roi).reshape(4,2).tolist()
    analyze(capture,args.probe,output/'detections.json',output/'observed')
    prepare(output/'observed',capture,output/'prepared',paper_polygon=roi,skip_nominal_ik=True)
    result=plan(output/'prepared',capture,output/'table_grasp',ik_hint_file=args.ik_hints)
    if not result['success']:raise ValueError('Initial grasp IK failed: '+str(result.get('error')))
    return output/'table_grasp/result.json'


def robot_planning_state(capture, table_plan, state, output):
    """Re-express fixed cached scene through measured waist FK; no new images.

    Supported pelvis is assumed fixed. This cannot compensate unknown gantry
    translation or an object being moved after the initial observation.
    """
    from analyze_real_grasp_frame import urdf_transform
    from x2_kinematics.model_config import selected_urdf
    output.mkdir()
    original=json.loads((capture/'metadata.json').read_text(encoding='utf8'))
    joints=copy.deepcopy(original['joint_states'])
    old={j['name']:j['position'] for j in joints['waist']['joints']}
    waist_names=[j['name'] for j in joints['waist']['joints']]
    current=dict(zip(waist_names,state['waist_feedback']['q_rad']))
    delta=np.linalg.inv(urdf_transform(selected_urdf(),current,'pelvis','torso_link'))@urdf_transform(selected_urdf(),old,'pelvis','torso_link')
    arms=dict(zip(state['joint_names'],state['q_rad']))
    for group,values in (('waist',current),('arm',arms)):
        for joint in joints[group]['joints']:joint['position']=float(values[joint['name']])
        joints[group]['source']='current panel encoder snapshot; not a new RGB-D observation'
    # Deliberately do not copy image timestamps into this kinematic-only file.
    write(output/'metadata.json',dict(joint_states=joints,kind='kinematic_planning_state',
        vision_capture=str(capture),head_geometry_source='unchanged head configuration from initial observation',
        panel_feedback=str(output/'panel_feedback.json')))
    write(output/'panel_feedback.json',state)
    plan=json.loads(Path(table_plan).read_text(encoding='utf8'))
    plan['T_torso_table']=delta@np.array(plan['T_torso_table'])
    for choice in plan['choices_torso'].values():choice['T']=delta@np.array(choice['T'])
    for row in plan.get('ik_log',[]):row['target_torso']=delta@np.array(row['target_torso'])
    plan['cached_vision_capture']=str(capture)
    plan['reexpression']='encoder-only pelvis-to-torso frame update; no new recognition'
    write(output/'table_plan.json',plan)
    return plan


def execute_roles(capture, table_plan, output, args, event):
    from check_real_grasp_collision_v1 import build
    from plan_real_coarse_approach_v1 import plan as coarse
    from execute_real_grasp_v1 import Panel, run as execute
    panel=Panel()
    for role in ('socket','plug'):
        if (output/'ABORT').exists():raise ValueError('Abort flag received')
        state=panel.state();ready(state)
        folder=output/role;folder.mkdir()
        targets=robot_planning_state(capture,table_plan,state,folder/'kinematics')
        collision=build(folder/'kinematics',folder/'kinematics/table_plan.json',folder/'collision',pregrasp_height=.02)
        if not all(v['clear'] for v in collision['roles'][role]['stages'].values()):
            raise ValueError('Unreachable or colliding cached grasp: '+role)
        # Re-read robot joints immediately before planning the next moving arm.
        write(folder/'panel_before_plan.json',panel.state())
        path=coarse(folder/'kinematics',folder/'collision',role,folder/'coarse',folder/'panel_before_plan.json')
        if not path['success']:raise ValueError('Approach planning failed: '+str(path.get('error')))
        action={k:path[k] for k in ('role','side','initial_q14','path')}
        action.update(instance_id=state['instance_id'],
            expected_cartesian_stiffness=state['cartesian']['stiffness'],
            expected_cartesian_damping=state['cartesian']['damping'],
            T_torso_pregrasp=collision['roles'][role]['stages']['pregrasp']['target_torso'],
            T_torso_grasp=targets['choices_torso'][role]['T'],
            table_normal_torso=np.array(targets['T_torso_table'])[:3,2],
            perception_mode='initial_observation_once_cached_targets',source_capture=str(capture))
        write(folder/'action_plan.json',action)
        for phase in ('approach','refine','grasp'):
            if (output/'ABORT').exists():raise ValueError('Abort flag received')
            event('start',role=role,phase=phase)
            result=execute(action,phase,folder/phase,execute=True,
                estimated_force_diagnostic_only=args.estimated_force_diagnostic_only,
                collision_scene=folder/'collision' if phase!='grasp' else None,
                abort_file=output/'ABORT')
            event('finished',role=role,phase=phase,completed=result.get('execution_completed',False),
                error=result.get('error'),report=str(folder/phase/'result.json'))
            if not result.get('execution_completed'):raise ValueError(role+'/'+phase+': '+str(result.get('error')))


def run(args):
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=False)
    report=dict(execute=args.execute,events=[],execution_completed=False,object_grasp_success=None,
        perception_policy='initial observation only; no recognition after target caching',
        known_limits=['Nominal hand-eye and user-accepted145mm TCP; no measured calibration',
            'Fixed supported pelvis and unchanged objects after initial observation',
            'Vendor closed-finger collision model; open envelope/held object not measured'])
    def event(name,**values):
        item=dict(event=name,time_ns=time.time_ns(),**values);report['events'].append(item)
        print(json.dumps(item,ensure_ascii=False),flush=True);write(output/'result.json',report)
    try:
        if args.execute:
            from execute_real_grasp_v1 import Panel
            ready(Panel().state())
        if args.cache_root:
            capture=args.cache_root/'onboard/initial_capture';table_plan=args.cache_root/'table_grasp/result.json'
            if not capture.is_dir() or not table_plan.is_file():raise ValueError('Incomplete initial-observation cache')
            event('reuse_explicit_initial_cache',cache_root=str(args.cache_root))
        else:
            capture=args.capture or capture_once(output,args.ssh_host)
            event('initial_capture',capture=str(capture))
            table_plan=prepare_once(capture,output,args)
        cached=json.loads(table_plan.read_text(encoding='utf8'))
        if not cached.get('success'):raise ValueError('Cached grasp selection was not successful')
        from x2_kinematics.real_grasp import digest
        report.update(capture=str(capture),table_plan=str(table_plan),
            source_rgbd_sha256=digest(capture/'rgbd.npz'),prepared=True)
        event('targets_cached',role_to_arm=cached['role_to_arm'])
        if args.execute:
            execute_roles(capture,table_plan,output,args,event)
            report['execution_completed']=True
            report['visual_verification_required']=True
            event('both_grasp_motion_sequences_completed')
        else:event('prepare_only_no_motion')
    except Exception as error:
        report['error']=repr(error);event('stopped',error=repr(error))
    finally:write(output/'result.json',report)
    return report


def parser():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    sources=p.add_mutually_exclusive_group()
    sources.add_argument('--capture',type=Path,help='One initial RGB-D capture to process exactly once')
    sources.add_argument('--cache-root',type=Path,help='Explicitly resume an existing immutable initial observation cache')
    p.add_argument('--ssh-host',default='agi@10.0.1.41')
    p.add_argument('--perception-python',type=Path,default=ROOT.parent/'dual_arm_peg_in_hole/.venv/Scripts/python.exe')
    p.add_argument('--model',type=Path,default=ROOT.parents[1]/'YOLO/runs/plug_socket_20261031_125946/weights/best.pt')
    p.add_argument('--probe',type=Path,default=ROOT/'reports/real_grasp_onboard_20261031_v1/onboard/camera_probe_002.json')
    p.add_argument('--ik-hints',type=Path)
    p.add_argument('--paper-roi',type=float,nargs=8)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--estimated-force-diagnostic-only',action='store_true')
    return p


if __name__=='__main__':
    result=run(parser().parse_args())
    print(json.dumps({k:v for k,v in result.items() if k!='events'},ensure_ascii=False))
    sys.exit(1 if result.get('error') else 0)
