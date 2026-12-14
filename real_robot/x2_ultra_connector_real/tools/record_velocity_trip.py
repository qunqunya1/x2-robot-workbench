"""Read-only raw arm/command ring buffer; stop three seconds after a speed event."""
import argparse
from collections import deque
import json
from pathlib import Path
import time

import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--duration',type=float,default=300.)
    parser.add_argument('--limit',type=float,default=1.)
    args=parser.parse_args()
    if not np.isfinite(args.limit) or args.limit<=0:raise ValueError('Invalid diagnostic threshold')
    args.output.mkdir(parents=True,exist_ok=False)
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from aimdk_msgs.msg import JointStateArray,JointCommandArray
    rclpy.init();node=rclpy.create_node('xlq_velocity_trip_readonly')
    rows={g:deque(maxlen=6000) for g in ('arm','waist','command')}
    names={};counts={g:0 for g in rows};events=[];event_count=0;first_trip=None;maximum=0.
    def receive(msg,group):
        nonlocal first_trip,maximum,event_count
        now=time.monotonic_ns();source=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        fields=('position','velocity','stiffness','damping','effort') if group=='command' else ('position','velocity','effort')
        values=np.array([[getattr(j,k) for k in fields] for j in msg.joints],float)
        names[group]=[j.name for j in msg.joints];counts[group]+=1
        rows[group].append((now,source,values))
        if group!='arm' or not len(values):return
        index=int(np.argmax(np.abs(values[:,1])));speed=float(values[index,1]);maximum=max(maximum,abs(speed))
        if abs(speed)>args.limit:
            if first_trip is None:first_trip=now
            event_count+=1
            if len(events)<64:
                event=dict(received_ns=now,source_ns=source,joint=names[group][index],
                    reported_velocity=speed,limit=args.limit,q=values[:,0].tolist(),
                    reported_dq=values[:,1].tolist(),motor_errors=[int(j.error_code) for j in msg.joints])
                previous=next((row for row in reversed(rows['arm']) if row[1]<=source-20_000_000),None)
                if previous is not None and source>previous[1]:
                    event['position_difference_velocity_20ms']=(
                        (values[:,0]-previous[2][:,0])/((source-previous[1])*1e-9)).tolist()
                events.append(event)
            if event_count==1:print(json.dumps(events[0]),flush=True)
    qos=QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT)
    for group in ('arm','waist'):
        node.create_subscription(JointStateArray,'/aima/hal/joint/'+group+'/state',lambda m,g=group:receive(m,g),qos)
    node.create_subscription(JointCommandArray,'/aima/hal/joint/arm/command',lambda m:receive(m,'command'),qos)
    start=time.monotonic();print('READ_ONLY_PROBE_READY',flush=True)
    try:
        while time.monotonic()-start<args.duration and not (args.output/'STOP').exists():
            rclpy.spin_once(node,timeout_sec=.01)
            if first_trip is not None and time.monotonic_ns()-first_trip>3_000_000_000:break
    finally:
        arrays={}
        for group,buffer in rows.items():
            arrays[group+'_received_ns']=np.array([r[0] for r in buffer],dtype=np.int64)
            arrays[group+'_source_ns']=np.array([r[1] for r in buffer],dtype=np.int64)
            arrays[group+'_values']=np.array([r[2] for r in buffer])
        np.savez_compressed(args.output/'raw_ring.npz',**arrays)
        receipt=dict(robot_commands_sent=0,joint_names=names,counts=counts,limit=args.limit,
            raw_velocity_peak=maximum,event_count=event_count,events=events,
            fields_state=['position','velocity','effort'],fields_command=['position','velocity','stiffness','damping','effort'])
        (args.output/'summary.json').write_text(json.dumps(receipt,indent=2),encoding='utf8')
        print(json.dumps(dict(event_count=event_count,raw_velocity_peak=maximum,counts=counts)),flush=True)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
