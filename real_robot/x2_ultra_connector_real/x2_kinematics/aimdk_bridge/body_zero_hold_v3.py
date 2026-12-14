"""Suspended X2 waist/leg zero reference with persistent joint position hold.

Dry-run by default. Separate from the arm command channel. No MC operations,
gain/effort-limit overrides, force-zeroing, or automatic motion retries.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import time
import xml.etree.ElementTree as ET

import numpy as np

LEG_NAMES=tuple(side+'_'+part+'_joint' for side in ('left','right') for part in
    ('hip_pitch','hip_roll','hip_yaw','knee','ankle_pitch','ankle_roll'))
WAIST_NAMES=('waist_yaw_joint','waist_pitch_joint','waist_roll_joint')
GROUPS=dict(leg=LEG_NAMES,waist=WAIST_NAMES)
KP=dict(leg=np.array([120,120,80,160,100,80]*2,float),waist=np.array([160,240,160],float))
KD=dict(leg=np.array([12,12,8,16,10,8]*2,float),waist=np.array([16,24,16],float))
KI=dict(leg=np.full(12,6.),waist=np.full(3,8.))
VMAX=dict(leg=.02,waist=.01)


def quintic(t):
    u=float(np.clip(t,0,1))
    return u**3*(10+u*(-15+6*u)),30*u*u*(1-u)*(1-u)


def duration(initial):
    return max(12.,max(1.875*float(np.max(np.abs(q)))/VMAX[g] for g,q in initial.items()))


def capture_effort(torque,velocity,damping):
    """At q_target=q and v_target=0, total torque stays at measured torque."""
    return np.asarray(torque)+np.asarray(damping)*np.asarray(velocity)


def torque_admissible(total,startup,effort_limit):
    # Preserve an already supported load, bound the NEW correction separately,
    # and retain the original half-motor-limit cap on total/measured torque.
    return bool(np.all(np.abs(total)<=.5*effort_limit) and
                np.all(np.abs(total-startup)<=.25*effort_limit))


def model_limits(path):
    root=ET.parse(path).getroot();by_name={j.get('name'):j for j in root.findall('joint')}
    return {g:np.array([[float(by_name[n].find('limit').get(k)) for k in ('lower','upper','effort')] for n in names]) for g,names in GROUPS.items()}


def decode(message,names):
    if message.state.value!=0:raise ValueError('Joint group fault')
    lookup={j.name if j.name.endswith('_joint') else j.name+'_joint':j for j in message.joints}
    if set(lookup)!=set(names) or len(message.joints)!=len(names):raise ValueError('Unexpected body joint names')
    joints=[lookup[n] for n in names]
    if any(j.error_code!=0 for j in joints):raise ValueError('Joint motor fault')
    values=np.array([[j.position,j.velocity,j.effort] for j in joints],float)
    if not np.isfinite(values).all():raise ValueError('Nonfinite body feedback')
    return values


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--urdf',type=Path,required=True);p.add_argument('--execute',action='store_true')
    p.add_argument('--checked-plan',type=Path)
    p.add_argument('--handoff-pid',type=int,help='Replace only an owned, fault-holding body controller after full preflight')
    p.add_argument('--supported-and-clear',action='store_true');a=p.parse_args()
    if a.execute and not a.supported_and_clear:raise ValueError('Suspension and leg clearance must be confirmed')
    a.output.mkdir(parents=True,exist_ok=False);limits=model_limits(a.urdf)
    checked=json.loads(a.checked_plan.read_text()) if a.checked_plan else None
    if a.execute and (checked is None or not checked.get('success')):raise ValueError('Accepted collision sweep required')
    arm_names=tuple(n for n in (checked or {}).get('initial_q',{}) if any(part in n for part in ('shoulder','elbow','wrist')))
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from aimdk_msgs.msg import JointStateArray,JointCommandArray,JointCommand
    rclpy.init();node=Node('xlq_suspended_body_zero_hold_v3')
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    incoming={};pubs={};sequence=0;stop=False;last_source={}
    topics={g:'/aima/hal/joint/'+g+'/command' for g in GROUPS}
    def receive(msg,group):incoming[group]=(msg,time.monotonic_ns())
    for g in GROUPS:
        node.create_subscription(JointStateArray,'/aima/hal/joint/'+g+'/state',lambda msg,g=g:receive(msg,g),qos)
    if arm_names:node.create_subscription(JointStateArray,'/aima/hal/joint/arm/state',lambda msg:receive(msg,'arm'),qos)
    def feedback():
        now=time.monotonic_ns();ros=node.get_clock().now().nanoseconds;result={}
        for g,names in GROUPS.items():
            msg,received=incoming[g];src=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if not 0<=(now-received)*1e-9<=.1 or not -.01<=(ros-src)*1e-9<=.05:raise ValueError(g+' feedback stale')
            if src<last_source.get(g,0):raise ValueError(g+' source timestamp reversed')
            last_source[g]=src;result[g]=decode(msg,names)
        return result
    # Discovery and feedback only, before any command publisher exists.
    deadline=time.monotonic()+4
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
    data=feedback();initial={g:v[:,0].copy() for g,v in data.items()}
    old_gids={g:set() for g in GROUPS}
    if a.handoff_pid:
        process=Path('/proc')/str(a.handoff_pid);tokens=(process/'cmdline').read_bytes().decode().split('\0')
        own_root=a.output.resolve().parent
        if not any(Path(t).name=='body_zero_hold.py' and Path(t).is_relative_to(own_root) for t in tokens):raise ValueError('Handoff process is not this project body controller')
        old_output=Path(tokens[tokens.index('--output')+1])
        old_state=json.loads((old_output/'state.json').read_text())
        if old_state['phase']!='holding_fault':raise ValueError('Handoff requires an inspected fault-held body posture')
    for g,q in initial.items():
        if np.any(q<limits[g][:,0]-.0524) or np.any(q>limits[g][:,1]+.0524):raise ValueError('Initial body joint exceeds recoverable model bounds')
        if np.any(np.abs(data[g][:,1])>.04):raise ValueError('Body must be stationary before takeover')
        if np.any(np.abs(data[g][:,2])>.5*limits[g][:,2]):raise ValueError('Initial measured torque exceeds half motor limit')
        writers=node.get_publishers_info_by_topic(topics[g])
        if writers:
            if not a.handoff_pid or len(writers)!=1 or writers[0].node_name!='xlq_suspended_body_zero_hold_v1':raise ValueError('Another '+g+' command publisher exists')
            old_gids[g].add(tuple(writers[0].endpoint_gid))
        if node.count_subscribers(topics[g])<1:raise ValueError('No '+g+' command receiver discovered')
        if not np.all((limits[g][:,0]<=0)&(limits[g][:,1]>=0)):raise ValueError('Zero is outside model limits')
        if checked and np.max(np.abs(q-np.array([checked['initial_q'][n] for n in GROUPS[g]])))>.01:
            raise ValueError('Body moved after collision sweep')
    if arm_names:
        arm_reference=np.array([checked['initial_q'][n] for n in arm_names])
        if np.max(np.abs(decode(incoming['arm'][0],arm_names)[:,0]-arm_reference))>.01:raise ValueError('Arms moved after collision sweep')
    seconds=duration(initial)
    info=dict(executed=False,initial_q={g:q.tolist() for g,q in initial.items()},target_q={g:[0.]*len(q) for g,q in initial.items()},
        kp={g:v.tolist() for g,v in KP.items()},kd={g:v.tolist() for g,v in KD.items()},duration_s=seconds,
        source='SDK body command groups; measured startup pose; quintic reference; supported suspended pelvis',
        command_topics=topics,arm_commands_sent=0,commands_sent=0)
    (a.output/'preflight.json').write_text(json.dumps(info,indent=2),encoding='utf8')
    if not a.execute:
        print(json.dumps(info));node.destroy_node();rclpy.shutdown();return
    if a.handoff_pid:
        os.kill(a.handoff_pid,signal.SIGTERM);deadline=time.monotonic()+1
        while Path('/proc',str(a.handoff_pid)).exists():
            if time.monotonic()>deadline:raise RuntimeError('Old owned controller did not exit; no new publisher created')
            rclpy.spin_once(node,timeout_sec=.005)
        data=feedback();initial={g:v[:,0].copy() for g,v in data.items()}
    for g in GROUPS:pubs[g]=node.create_publisher(JointCommandArray,topics[g],qos)
    start=time.monotonic();last_tick=start;last_graph=start;last_save=0.;fault=None;hold=None;settled=None
    startup_tau={g:v[:,2].copy() for g,v in data.items()}
    startup_dq={g:v[:,1].copy() for g,v in data.items()}
    integral={g:np.zeros(len(names)) for g,names in GROUPS.items()}
    hold_tau=hold_dq=None
    last_good={g:v.copy() for g,v in data.items()}
    log=(a.output/'trace.jsonl').open('x',encoding='utf8')
    def interrupted(*_):
        nonlocal stop
        stop=True
    signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
    print(json.dumps(dict(started=True,duration_s=seconds,output=str(a.output))),flush=True)
    def tick():
        nonlocal last_tick,last_graph,last_save,fault,hold,settled,sequence,last_good,stop,hold_tau,hold_dq
        now=time.monotonic();elapsed=now-start;dt=min(.04,max(0,now-last_tick));fresh=None
        def latch(reason):
            nonlocal fault,hold,hold_tau,hold_dq
            if fault is None:
                fault=str(reason);hold={g:last_good[g][:,0].copy() for g in GROUPS}
                hold_tau={g:last_good[g][:,2].copy() for g in GROUPS}
                hold_dq={g:last_good[g][:,1].copy() for g in GROUPS}
                print(json.dumps(dict(holding_fault=fault)),flush=True)
        try:
            fresh=feedback()
            if arm_names:
                arm_msg,arm_received=incoming['arm']
                if (time.monotonic_ns()-arm_received)*1e-9>.15:raise ValueError('Arm feedback stale during body reposition')
                if np.max(np.abs(decode(arm_msg,arm_names)[:,0]-arm_reference))>.03:raise ValueError('Arms moved outside body-sweep tolerance')
            if now-last_tick>.1:raise ValueError('Body control callback gap exceeded100ms')
            if now-last_graph>.25:
                last_graph=now
                if any(any(ep.node_name!=node.get_name() and tuple(ep.endpoint_gid) not in old_gids[g] for ep in node.get_publishers_info_by_topic(topics[g])) for g in GROUPS):
                    stop=True;print(json.dumps(dict(stopped='Body command ownership changed')),flush=True);return
            for g,v in fresh.items():
                low=np.minimum(limits[g][:,0],initial[g])-.003;high=np.maximum(limits[g][:,1],initial[g])+.003
                if np.any(v[:,0]<low) or np.any(v[:,0]>high):raise ValueError(g+' actual joint limit exceeded')
                if np.any(np.abs(v[:,1])>.12):raise ValueError(g+' actual speed exceeded0.12rad/s')
                if np.any(np.abs(v[:,2])>.5*limits[g][:,2]):raise ValueError(g+' measured torque exceeded half motor limit')
            if (a.output/'HOLD_CURRENT').exists():raise ValueError('Manual hold-current flag')
            last_good={g:v.copy() for g,v in fresh.items()}
        except Exception as error:
            latch(repr(error))
        last_tick=now
        gain=1. if a.handoff_pid else quintic(elapsed/3.)[0]
        u,du=quintic((elapsed-3.)/seconds)
        commands={};errors={};feedforward={};total_effort={}
        for g,names in GROUPS.items():
            q=hold[g] if hold is not None else initial[g]*(1-u)
            velocity=np.zeros(len(names)) if hold is not None else -initial[g]*du/seconds
            kp=KP[g]*gain;kd=.5+(KD[g]-.5)*gain
            bias=capture_effort(startup_tau[g],startup_dq[g],kd)+integral[g]
            if hold is not None:bias=capture_effort(hold_tau[g],hold_dq[g],kd)
            if fresh is not None:
                error=q-fresh[g][:,0]
                if fault is None and elapsed>=3:
                    updated=np.clip(integral[g]+KI[g]*error*dt,-.1*limits[g][:,2],.1*limits[g][:,2])
                    candidate=capture_effort(startup_tau[g],startup_dq[g],kd)+updated
                    trial=kp*error+kd*(velocity-fresh[g][:,1])+candidate
                    if torque_admissible(trial,startup_tau[g],limits[g][:,2]):integral[g]=updated;bias=candidate
                predicted=kp*error+kd*(velocity-fresh[g][:,1])+bias;errors[g]=error.tolist();total_effort[g]=predicted.tolist()
                if fault is None and (np.max(np.abs(error))>.1 or not torque_admissible(predicted,startup_tau[g],limits[g][:,2])):
                    latch(g+' tracking/command torque guard')
                    q=hold[g];velocity=np.zeros(len(names));bias=capture_effort(hold_tau[g],hold_dq[g],kd)
            command=JointCommandArray();stamp=node.get_clock().now().nanoseconds
            command.header.stamp.sec=stamp//10**9;command.header.stamp.nanosec=stamp%10**9
            if hasattr(command.header,'sequence'):command.header.sequence=sequence
            if hasattr(command.header,'frame_id'):command.header.frame_id='xlq_supported_body_hold'
            for i,name in enumerate(names):
                j=JointCommand();j.name=name;j.position=float(q[i]);j.velocity=float(velocity[i]);j.effort=float(bias[i]);j.stiffness=float(kp[i]);j.damping=float(kd[i]);command.joints.append(j)
            pubs[g].publish(command);sequence+=1;commands[g]=q.tolist();feedforward[g]=bias.tolist()
        if fresh is not None and fault is None and u>=1:
            if all(np.max(np.abs(v[:,0]))<.02 and np.max(np.abs(v[:,1]))<.04 for v in fresh.values()):
                if settled is None:settled=now
            else:settled=None
        if now-last_save>.2:
            last_save=now
            record=dict(elapsed_s=elapsed,phase='holding_fault' if fault else 'holding_zero' if u>=1 else 'returning_zero' if elapsed>=3 else 'capturing_current_pose',fault=fault,
                zero_reached=settled is not None and now-settled>=3,command_q=commands,
                feedback={g:v.tolist() for g,v in fresh.items()} if fresh else None,kp={g:(v*gain).tolist() for g,v in KP.items()},
                commands_sent=sequence,arm_commands_sent=0,feedforward_Nm=feedforward,predicted_total_Nm=total_effort,
                capture_tau_Nm={g:v.tolist() for g,v in startup_tau.items()},callback_dt_s=dt)
            (a.output/'state.tmp').write_text(json.dumps(record),encoding='utf8');(a.output/'state.tmp').replace(a.output/'state.json')
            log.write(json.dumps(record)+'\n');log.flush()
    node.create_timer(.02,tick)
    try:
        while rclpy.ok() and not stop:rclpy.spin_once(node,timeout_sec=.002)
    finally:
        log.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
