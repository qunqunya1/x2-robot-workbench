"""最简单的固定姿态IMU漂移测试：扣前5秒均值，50/100/200Hz双重积分。

仅需 NumPy；读取 monitor_imu_timing.py 保存的CSV，不连接机器人。
假定标定段静止、之后姿态不变，初始速度和位置为0。没有姿态融合或零速修正。
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def double_integral(acceleration,dt):
    velocity=np.zeros_like(acceleration,dtype=float)
    position=np.zeros_like(acceleration,dtype=float)
    for i in range(1,len(acceleration)):
        velocity[i]=velocity[i-1]+.5*(acceleration[i-1]+acceleration[i])*dt
        position[i]=position[i-1]+.5*(velocity[i-1]+velocity[i])*dt
    return velocity,position


def load_csv(path):
    with Path(path).open(newline='',encoding='utf8') as stream:
        rows=list(csv.DictReader(stream))
    stamps=np.array([int(row['source_ns']) for row in rows],dtype=np.int64)
    acceleration=np.array([[float(row[k]) for k in ('ax','ay','az')] for row in rows])
    if len(stamps)<2 or np.any(stamps<=0) or np.any(np.diff(stamps)<=0):
        raise ValueError('需要至少两条有效、严格递增的IMU源时间戳')
    if not np.isfinite(acceleration).all():raise ValueError('加速度存在非有限数值')
    return (stamps-stamps[0])*1e-9,acceleration


def compare(t,acceleration,seconds=60.,calibration_seconds=5.,rates=(50,100,200)):
    if seconds<=0 or calibration_seconds<=0:raise ValueError('积分和标定时长必须为正')
    if t[-1]<calibration_seconds+seconds:raise ValueError('数据不足以覆盖标定段和积分段')
    baseline=acceleration[t<calibration_seconds].mean(axis=0)
    result=[];trajectories={}
    for rate in rates:
        if rate<=0 or abs(seconds*rate-round(seconds*rate))>1e-8:
            raise ValueError('频率必须为正，且时长需包含整数个积分步')
        elapsed=np.arange(round(seconds*rate)+1)/rate
        query=calibration_seconds+elapsed
        # 在源时间轴上做线性插值；三种频率用同一原始文件、基线和时段。
        sampled=np.column_stack([np.interp(query,t,acceleration[:,i]) for i in range(3)])-baseline
        velocity,position=double_integral(sampled,1./rate)
        result.append(dict(rate_hz=rate,dt_s=1./rate,duration_s=seconds,
            position_xyz_m=position[-1].tolist(),displacement_m=float(np.linalg.norm(position[-1])),
            velocity_xyz_m_s=velocity[-1].tolist(),velocity_norm_m_s=float(np.linalg.norm(velocity[-1]))))
        trajectories[rate]=np.column_stack([elapsed,sampled,velocity,position])
    return dict(calibration_seconds=calibration_seconds,baseline_acceleration_m_s2=baseline.tolist(),
        method='source-time linear resampling; initial mean subtraction; trapezoidal double integration',
        assumption='fixed orientation, initial velocity zero; integration output is not measured ground-truth displacement',
        anti_alias_filter=False,results=result),trajectories


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv',type=Path);p.add_argument('--seconds',type=float,default=60.)
    p.add_argument('--calibration-seconds',type=float,default=5.)
    p.add_argument('--output',type=Path);args=p.parse_args()
    t,a=load_csv(args.csv)
    result,trajectories=compare(t,a,args.seconds,args.calibration_seconds)
    result['source_csv']=str(args.csv.resolve())
    print('Hz    dt/ms        X/m         Y/m         Z/m      位移模长/m')
    for row in result['results']:
        x,y,z=row['position_xyz_m']
        print(f"{row['rate_hz']:3d}   {row['dt_s']*1000:6.1f}  {x:10.5f}  {y:10.5f}  {z:10.5f}  {row['displacement_m']:12.5f}")
    if args.output:
        args.output.mkdir(parents=True,exist_ok=False)
        (args.output/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
        for rate,trace in trajectories.items():
            np.savetxt(args.output/f'{rate}hz.csv',trace,delimiter=',',comments='',
                header='time_s,ax_m_s2,ay_m_s2,az_m_s2,vx_m_s,vy_m_s,vz_m_s,px_m,py_m,pz_m')


if __name__=='__main__':main()
