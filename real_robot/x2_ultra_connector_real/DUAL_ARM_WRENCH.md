# 持续接收反馈的双臂六维末端外力估计

日期：2026-10-29。完成范围：独立调用接口、九组 Pinocchio/MuJoCo 仿真、左右臂串扰和方向检查。尚未接入实机数据。

## 输入和输出

核心文件：`x2_kinematics/dual_wrench.py`。

本文描述原始估计器的躯干轴输出。如果要替代安装在法兰上的六维传感器，请使用新增 `VirtualFlangeSensorEstimator`，其局部轴、传感器原点及符号配置见 `FLANGE_SENSOR.md`。

每次输入一个 `JointFeedback`：

- `timestamp_s`：单调递增、与关节状态和力矩同步的时间戳，单位 s。
- `q_rad`、`dq_rad_s`：左右臂共 14 个关节角和关节速度。
- `actuator_torque_Nm`：包含 PD 与额外前馈贡献的总实际关节驱动力矩，不是单独的重力补偿项。
- `torque_source`：`measured` 或明确标记的 `reconstructed`。
- `saturated`：左右臂各自的饱和状态。

关节顺序固定为左七关节、右七关节，每臂按肩 pitch、肩 roll、肩 yaw、肘、腕 yaw、腕 pitch、腕 roll 排列。不要直接按未经核对的消息数组顺序传入。

输出 `DualWrenchResult` 中：

- `wrench`、`raw_wrench` 为 2×6 数组，第一行为左臂，第二行为右臂。
- 分量顺序 `[Fx,Fy,Fz,Mx,My,Mz]`，单位 `[N,N,N,N·m,N·m,N·m]`。
- 约定为环境施加给机器人的力/力矩；轴向在 torso_link 中表达，参考点为配置的腕部/TCP。
- `valid`、`reasons`、条件数和拟合残差分别按臂输出。
- `window_start_s` / `window_end_s` 标明过去的估计窗口，`available_at_s` 是当前结果可用时刻。

## 调用示例

在已安装的 Pinocchio 环境中使用：

```python
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.dual_wrench import DualArmWrenchEstimator, JointFeedback

# 下列运动项与当前仿真匹配；实机应替换为经核对/辨识的参数。
dynamics = PinocchioDynamics(rotor_inertia=0.005, viscous_damping=0.03)
estimator = DualArmWrenchEstimator(dynamics, window_s=0.005)

def on_joint_feedback(timestamp, q, dq, total_actuator_torque):
    result = estimator.update(JointFeedback(timestamp, q, dq, total_actuator_torque))
    if result is None:
        return  # 尚未积满第一个窗口
    left = result.wrench[0]
    right = result.wrench[1]
    return result.as_dict()  # 包含逐臂有效标志；不得丢弃这些标志
```

估计器只接收关节数据，不接受外力真值、期望外力或仿真加速度。可通过 `feedback_from_impedance()` 从目标角/PD/额外力矩生成明确标记的重建反馈，但重建值不是独立的实际力矩测量。

## 时间对齐和异常处理

估计器积累高频反馈中的上一时刻力矩，按实际时间间隔积分，并与同一窗口内的速度变化对应。再由 Pinocchio 的 M/h/J 计算残差和六维外力，最后做 10 Hz 输出低通。

默认 1 kHz 输入、5 ms 窗口时输出 200 Hz。测试也覆盖 500 Hz 输入、10 ms 窗口，对应 100 Hz 输出。存在采样抖动时按实际窗口时长计算，而不是强行套用标称周期。

输入时间倒退、超过 `max_sample_gap_s`（默认 4 ms）、NaN 或力矩来源改变时，会清除状态并报错；之后需要重新积满窗口，不会返回旧值并标记有效。单臂饱和只使该臂输出无效。数值有效不等于实机精度已验证。

输出仍包含过去窗口和低通滤波的延迟，不是瞬时无延迟力传感器。实际反馈频率、时间同步、限幅与固件内部滤波需另行核对。

## 九组扩展仿真

本轮使用实际安装的 Pinocchio 4.1.0 计算模型，MuJoCo 3.13.0 施加载荷并进行动力学积分。内环为关节阻抗，额外前馈仅补偿重力。

1. 仅左臂六轴正负加载，检查右臂误报。
2. 仅右臂六轴正负加载，检查左臂误报。
3. 双臂同时不同轴、不同幅值加载。
4. 前伸姿态双臂加载。
5. 外展姿态双臂加载。
6. 双臂运动中分别施加变化的混合六维载荷。
7. 双臂运动但不施加外载，检查自身运动误判。
8. 人工偏移 TCP 下的运动加载，检查作用点与力矩映射。
9. 500 Hz 反馈下的运动加载。

静态载荷为左侧各轴 ±2 N / ±0.08 N·m，右侧为 ±1.6 N / ±0.06 N·m，双臂同时加载时特意使用不同轴。总计 87 s 物理仿真、96 项正负方向检查，全部通过。

判据在运行前写入 protocol.json：无噪声的评价窗口每臂力误差 RMSE <0.15 N、力矩误差 RMSE <0.015 N·m；单侧加载时未加载臂的全程误报峰值 <0.01 N / <0.001 N·m；不允许数值无效、越限、碰撞和力矩饱和。

模拟噪声诊断单独报告，不把它混写成无噪声判据：每个反馈样本 q 标准差 0.0001 rad、dq 0.001 rad/s、力矩 0.01 N·m，独立高斯。同一物理状态下运行两个独立估计器，分别接收无噪声和模拟加噪反馈。

## 测试结果概述

- 1 kHz 反馈、双臂运动加载：左/右臂力 RMSE 约 0.0187 / 0.0165 N；加模拟噪声后约 0.0613 / 0.0605 N。
- 500 Hz 反馈、运动加载：左/右臂力 RMSE 约 0.0178 / 0.0376 N；加模拟噪声后约 0.0641 / 0.0732 N。
- 固定底座单侧加载，未加载臂的无噪声误报仅在数值舍入量级，没有发现索引交换或算法串扰；这不是对真实浮动躯干耦合的验证。
- 人工 TCP 平移 `[0.01,-0.015,0.08]` m 测试通过。它是无质量的参考点偏移，不是实际 OmniPicker 的几何/质量标定。
- 七项新接口测试通过，覆盖高频力矩因果积分、时间抖动、缺测重置、时间倒退/NaN、来源切换、逐臂饱和以及重建来源标记。

## 查看和重跑

结果：`reports/dual_wrench_streaming/测试报告.md`、`summary.json`、逐案例 NPZ 和六分量曲线。

```powershell
.\run_local.ps1 -Mode dual-wrench
```

会创建新的时间戳目录，不覆盖本轮结果。使用已有独立 Pinocchio 环境，不连接机器人。

## 尚未覆盖的实机问题

本轮底座、腰腿固定，两个引擎使用同一源 URDF 和匹配的人工运动参数，驱动器为理想力矩执行器。没有真实夹爪/工件负载、减速器摩擦和迟滞、真实通信延迟或躯干加速度，也没有物理插头插座接触。无噪声极小误差和通过九组开发案例不能作为实机精度、所有姿态可观测性或装配成功保证。
