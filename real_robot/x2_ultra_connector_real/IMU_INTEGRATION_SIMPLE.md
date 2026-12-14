# 最简单的 IMU 积分漂移测试

入口：`tools/imu_integrate_simple.py`，仅需 NumPy，读取已保存CSV，不连接机器人。

先取开头5秒加速度均值作为基线；分别在50、100、200Hz的均匀源时间轴上插值，然后用固定步长将加速度积分成速度、速度积分成位置。三种频率使用同一文件、同一基线、同一时间段。

算法为：

```text
a = 加速度 - 开头5秒均值
v[i] = v[i-1] + (a[i-1] + a[i]) / 2 * dt
p[i] = p[i-1] + (v[i-1] + v[i]) / 2 * dt
```

在完整工程目录打开PowerShell，使用已有Python：

```powershell
& '../dual_arm_peg_in_hole/.venv/Scripts/python.exe' -B tools/imu_integrate_simple.py reports/lidar_imu_timing_20261102_run1/onboard/imu_0.csv --seconds 60 --output reports/imu_integration_new
```

`imu_0.csv` 是雷达，`imu_1.csv` 是同时采集的骨盆。`--seconds` 为基线标定之后的积分时长；标定时长用 `--calibration-seconds` 修改。输出目录需要是新目录，省略 `--output` 则只打印结果。

输入CSV需要 `source_ns,ax,ay,az` 列，时间戳单位ns，加速度单位m/s²。脚本使用传感消息的源时间戳，不把电脑接收时间作为IMU采样时间。

本次60秒结果：

| 积分频率 | 雷达位移模长 | 骨盆位移模长 |
| --- | --- | --- |
| 50Hz | 0.53179m | 1.33481m |
| 100Hz | 0.54738m | 1.10658m |
| 200Hz | 0.54906m | 1.07132m |

详细结果与图在 `reports/imu_integration_20261102_run1/`。

本算法假定标定段静止、后续姿态固定，初始速度和位置为0。去均值只适合固定姿态测试；没有姿态融合、在线偏置估计、低通抗混叠或零速更新。机身晃动、重力残差和噪声都会进入结果，不能把输出直接当真实移动距离，也不能只凭一次结果认定某个积分频率最准确。
