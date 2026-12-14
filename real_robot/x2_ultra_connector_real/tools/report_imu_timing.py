"""Analyze saved read-only IMU CSVs and plot timing, without ROS or hardware."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('capture',type=Path);args=p.parse_args()
    report=json.loads((args.capture/'summary.json').read_text(encoding='utf8'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.sans-serif']=['Microsoft YaHei','DejaVu Sans']
    plt.rcParams['axes.unicode_minus']=False
    count=len(report['topics'])
    fig,axes=plt.subplots(2,count,figsize=(6*count,6.5),constrained_layout=True,squeeze=False)
    extra={}
    for index,(topic,stats) in enumerate(report['topics'].items()):
        with (args.capture/f'imu_{index}.csv').open(newline='',encoding='utf8') as stream:
            rows=list(csv.reader(stream))[1:]
        if not rows:continue
        clocks=np.array([[int(v) for v in row[:3]] for row in rows],dtype=np.int64)
        payload=np.array([[float(v) for v in row[4:]] for row in rows])
        t=(clocks[:,0]-clocks[0,0])*1e-9;arrival=np.diff(clocks[:,0])*1e-6
        ages=(clocks[:,1]-clocks[:,2])*1e-6
        labels='胸前雷达 IMU' if '/lidar_chest_front/' in topic else '胸部 IMU' if '/chest/' in topic else '骨盆 IMU'
        for row,x,y,title in ((0,t[1:],arrival,'消息到达间隔'),(1,t,ages,'源时间戳表观年龄')):
            ax=axes[row,index];bins=np.floor(x/.1).astype(int)
            maximum=np.full(int(bins[-1])+1,-np.inf);np.maximum.at(maximum,bins,y)
            keep=np.isfinite(maximum)
            ax.plot(np.arange(len(maximum))[keep]*.1,maximum[keep],linewidth=.8)
            ax.set(title=f'{labels}：{title}（每100ms区间最大值）',xlabel='采样时间 / s',ylabel='ms')
            ax.grid(alpha=.25)
        changed=np.r_[True,np.any(payload[1:]!=payload[:-1],axis=1)]
        extra[topic]=dict(payload_changes=int(changed.sum()),
            quaternion_component_range=np.ptp(payload[:,:4],axis=0).tolist(),
            angular_velocity_component_range_rad_s=np.ptp(payload[:,4:7],axis=0).tolist(),
            acceleration_component_range_m_s2=np.ptp(payload[:,7:10],axis=0).tolist(),
            first_source_ns=int(clocks[0,2]),last_source_ns=int(clocks[-1,2]))
    fig.suptitle('机身IMU只读监听：到达间隔与源时间戳年龄')
    fig.savefig(args.capture/'timing.png',dpi=160);plt.close(fig)
    before={};after={}
    for name,dest in (('cpu_before.txt',before),('cpu_after.txt',after)):
        for line in (args.capture/name).read_text().splitlines():
            fields=line.split()
            if fields[0].startswith('cpu'):dest[fields[0]]=np.array([int(v) for v in fields[1:9]])
    busy={}
    for key in before:
        delta=after[key]-before[key];total=delta.sum()
        busy[key]=float(100*(1-(delta[3]+delta[4])/total)) if total else None
    (args.capture/'analysis.json').write_text(json.dumps(dict(payload=extra,cpu_busy_percent=busy),ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(dict(payload=extra,cpu_busy_percent=busy),ensure_ascii=False))


if __name__=='__main__':main()
