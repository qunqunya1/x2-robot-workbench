"""Read-only IMU timing capture; no actuator publishers or controller imports."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import time


def distribution(values):
    if not values:return None
    ordered=sorted(values)
    def percentile(fraction):
        index=(len(ordered)-1)*fraction;lower=int(index);upper=min(lower+1,len(ordered)-1)
        return ordered[lower]+(ordered[upper]-ordered[lower])*(index-lower)
    return dict(min=ordered[0],mean=statistics.fmean(values),median=percentile(.5),
        p95=percentile(.95),p99=percentile(.99),max=ordered[-1])


class TimingSeries:
    def __init__(self):
        self.received=[];self.source=[];self.age_ms=[];self.events=[]
        self.nonfinite=0;self.bad_quaternion=0;self.duplicate_payload=0;self.orientation_unavailable=0
        self.last_payload=None;self.last_change_ns=None;self.longest_unchanged_ms=0.

    def add(self,received_ns,wall_ns,source_ns,payload,orientation_available=True):
        if self.received:
            arrival_gap=(received_ns-self.received[-1])*1e-6
            source_gap=(source_ns-self.source[-1])*1e-6
            if arrival_gap>.05*1000 or source_gap>.05*1000 or source_ns<=self.source[-1]:
                self.events.append(dict(received_monotonic_ns=received_ns,source_ns=source_ns,
                    arrival_gap_ms=arrival_gap,source_gap_ms=source_gap))
        self.received.append(received_ns);self.source.append(source_ns)
        if source_ns>0:self.age_ms.append((wall_ns-source_ns)*1e-6)
        if not all(math.isfinite(value) for value in payload):self.nonfinite+=1
        if not orientation_available:self.orientation_unavailable+=1
        elif not .9<math.sqrt(sum(value*value for value in payload[:4]))<1.1:self.bad_quaternion+=1
        if self.last_payload==payload:
            self.duplicate_payload+=1
            self.longest_unchanged_ms=max(self.longest_unchanged_ms,(received_ns-self.last_change_ns)*1e-6)
        else:self.last_change_ns=received_ns
        self.last_payload=payload

    def summary(self,now_ns):
        arrival=[(b-a)*1e-6 for a,b in zip(self.received[:-1],self.received[1:])]
        source=[(b-a)*1e-6 for a,b in zip(self.source[:-1],self.source[1:])]
        span=(self.received[-1]-self.received[0])*1e-9 if len(self.received)>1 else 0.
        return dict(received=len(self.received),observed_hz=(len(self.received)-1)/span if span else None,
            arrival_interval_ms=distribution(arrival),positive_source_interval_ms=distribution([x for x in source if x>0]),
            apparent_source_age_ms=distribution(self.age_ms),
            arrival_gaps={str(t):sum(v>t for v in arrival) for t in (20,50,100,200,500)},
            source_gaps={str(t):sum(v>t for v in source) for t in (20,50,100,200,500)},
            duplicate_source_timestamps=sum(v==0 for v in source),backwards_source_timestamps=sum(v<0 for v in source),
            zero_source_timestamps=sum(v==0 for v in self.source),nonfinite_payloads=self.nonfinite,
            quaternion_norm_outside_0p9_1p1=self.bad_quaternion,orientation_marked_unavailable_samples=self.orientation_unavailable,
            consecutive_identical_payloads=self.duplicate_payload,
            longest_identical_payload_ms=self.longest_unchanged_ms,
            trailing_silence_ms=(now_ns-self.received[-1])*1e-6 if self.received else None,
            events=self.events)


def main():
    import os
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Imu
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--duration',type=float,default=180)
    p.add_argument('--topic',action='append',required=True);args=p.parse_args()
    if args.duration<=0:raise ValueError('duration must be positive')
    args.output.mkdir(parents=True,exist_ok=False)
    rclpy.init();node=rclpy.create_node('xlq_imu_timing_readonly',enable_rosout=False,start_parameter_services=False)
    series={topic:TimingSeries() for topic in args.topic};files={};writers={};subscriptions=[];frames={};sensor_metadata={}
    for index,topic in enumerate(args.topic):
        stream=(args.output/f'imu_{index}.csv').open('x',newline='',buffering=1024*1024)
        files[topic]=stream;writers[topic]=csv.writer(stream)
        writers[topic].writerow(('received_monotonic_ns','received_wall_ns','source_ns','frame_id',
            'qx','qy','qz','qw','wx','wy','wz','ax','ay','az'))
    def receive(message,topic):
        received=time.monotonic_ns();wall=time.time_ns()
        source=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        q=message.orientation;w=message.angular_velocity;a=message.linear_acceleration
        payload=(q.x,q.y,q.z,q.w,w.x,w.y,w.z,a.x,a.y,a.z)
        frames[topic]=message.header.frame_id
        sensor_metadata.setdefault(topic,dict(orientation_covariance=list(message.orientation_covariance),
            angular_velocity_covariance=list(message.angular_velocity_covariance),
            linear_acceleration_covariance=list(message.linear_acceleration_covariance)))
        series[topic].add(received,wall,source,payload,orientation_available=message.orientation_covariance[0]!=-1)
        writers[topic].writerow((received,wall,source,message.header.frame_id,*payload))
    qos=QoSProfile(depth=1000,reliability=ReliabilityPolicy.BEST_EFFORT)
    for topic in args.topic:
        subscriptions.append(node.create_subscription(Imu,topic,lambda m,t=topic:receive(m,t),qos))
    start=time.monotonic_ns();last_print=start;spin_max_ms=0.;error=None
    initial_cpu=Path('/proc/stat').read_text() if Path('/proc/stat').exists() else None
    started_wall=time.time_ns()
    try:
        while (time.monotonic_ns()-start)*1e-9<args.duration and not (args.output/'STOP').exists():
            before=time.monotonic_ns();rclpy.spin_once(node,timeout_sec=.01);now=time.monotonic_ns()
            spin_max_ms=max(spin_max_ms,(now-before)*1e-6)
            if now-last_print>10*10**9:
                status={t:dict(count=len(s.received),since_last_ms=(now-s.received[-1])*1e-6 if s.received else None) for t,s in series.items()}
                print(json.dumps(dict(elapsed_s=round((now-start)*1e-9,1),topics=status)),flush=True)
                last_print=now
    except KeyboardInterrupt:error='interrupted'
    except Exception as exc:error=repr(exc)
    finally:
        ended=time.monotonic_ns()
        for stream in files.values():stream.close()
        publishers={t:[dict(node=p.node_name,namespace=p.node_namespace,reliability=str(p.qos_profile.reliability))
            for p in node.get_publishers_info_by_topic(t)] for t in args.topic}
        report=dict(duration_s=(ended-start)*1e-9,started_wall_ns=started_wall,ended_wall_ns=time.time_ns(),
            qos=dict(reliability='BEST_EFFORT',depth=1000),affinity=sorted(os.sched_getaffinity(0)) if hasattr(os,'sched_getaffinity') else None,
            largest_spin_call_ms=spin_max_ms,frame_ids=frames,publishers=publishers,sensor_metadata=sensor_metadata,
            topics={t:series[t].summary(ended) for t in args.topic},error=error,robot_commands_sent=0,
            interpretation='Arrival gaps include transport and subscriber scheduling. Source age requires aligned clocks. Identical payloads alone do not establish sensor freezing.')
        (args.output/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
        if initial_cpu is not None:
            (args.output/'cpu_before.txt').write_text(initial_cpu)
            (args.output/'cpu_after.txt').write_text(Path('/proc/stat').read_text())
        print(json.dumps({k:v for k,v in report.items() if k!='topics'},ensure_ascii=False),flush=True)
        for topic,stats in report['topics'].items():
            print(json.dumps(dict(topic=topic,**{k:v for k,v in stats.items() if k!='events'})),flush=True)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
