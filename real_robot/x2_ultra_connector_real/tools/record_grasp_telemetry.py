"""Read-only source-stamped waist/arm/arm-command evidence for grasp diagnosis."""
import argparse,json,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from aimdk_msgs.msg import JointStateArray,JointCommandArray


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--duration',type=float,default=90);a=p.parse_args()
    a.output.mkdir(exist_ok=False);rclpy.init();node=Node('xlq_grasp_telemetry_readonly');rows={g:[] for g in ('waist','arm','command')};names={}
    def receive(msg,group):
        fields=('position','velocity','stiffness','damping','effort') if group=='command' else ('position','velocity','effort')
        names[group]=[j.name for j in msg.joints]
        rows[group].append([time.monotonic_ns(),msg.header.stamp.sec*10**9+msg.header.stamp.nanosec]+[float(getattr(j,k)) for j in msg.joints for k in fields])
    qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
    for group in ('waist','arm'):node.create_subscription(JointStateArray,'/aima/hal/joint/'+group+'/state',lambda msg,g=group:receive(msg,g),qos)
    node.create_subscription(JointCommandArray,'/aima/hal/joint/arm/command',lambda msg:receive(msg,'command'),qos)
    start=time.monotonic()
    while time.monotonic()-start<a.duration and not (a.output/'STOP').exists():rclpy.spin_once(node,timeout_sec=.01)
    np.savez_compressed(a.output/'telemetry.npz',**{g:np.array(v) for g,v in rows.items()})
    receipt=dict(joint_names=names,columns_state='received_monotonic_ns,source_ns,(position,velocity,effort) per joint',columns_command='received_monotonic_ns,source_ns,(position,velocity,stiffness,damping,effort) per joint',counts={g:len(v) for g,v in rows.items()},robot_commands_sent=0)
    (a.output/'receipt.json').write_text(json.dumps(receipt,indent=2),encoding='utf8');print(json.dumps(receipt),flush=True);node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
