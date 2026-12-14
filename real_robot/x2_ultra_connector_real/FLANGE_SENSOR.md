# 无实体六维力传感器时的法兰局部坐标输出

当前默认动力学已采用双 OmniPicker 模型，`configs/virtual_flange_sensor.json` 已配置官方工具安装坐标；原先单位变换占位配置保存在 `configs/virtual_flange_sensor_before_omnipicker.json`。用户已确认组件兼容并授权替换，实际传感器轴约定、抓取 TCP 和载荷仍未标定，`calibration_confirmed=False`。本页后面的六组历史报告使用替换前模型；新结果见 `reports/omnipicker_selected_v2`。

已实现 VirtualFlangeSensorEstimator。它接收原来的 JointFeedback，输出左右臂各自传感器局部坐标中的 [Fx,Fy,Fz,Mx,My,Mz]，单位 N 和 N·m。轴向随末端旋转，力矩关于配置的虚拟传感器原点计算。

实现：x2_kinematics/flange_sensor.py。旧 DualArmWrenchEstimator 的躯干轴输出保持兼容；给部署模型准备输入时使用本适配接口。

## 坐标与参考点

每臂都要提供 T_wrist_sensor，定义为“把传感器坐标转换到 X2 wrist_roll_link 坐标”的 4×4 刚体变换。前三列为传感器三个轴在腕部坐标中的方向，最后一列前三项为传感器原点在腕部坐标中的位置，单位米。

这里的“传感器”可以是与训练约定一致的虚拟传感器，不要求实际安装硬件。不要把夹爪指尖 TCP 当成法兰传感器原点；也不要默认传感器 Z 轴就是插入轴。左右臂的安装变换分别配置。

对躯干轴下、关于估计点 P 的输出，先平移力矩参考点，再旋转轴向：

```text
r = p_sensor - p_point                 # 均在 torso_link 中表达
F_sensor = R_torso_sensor.T @ F_torso
M_sensor = R_torso_sensor.T @ (M_point_torso - cross(r, F_torso))
```

如果后端本来已经使用偏移 TCP，适配器先换算该估计点到传感器的变换，避免把 TCP 平移重复计入。时间滤波在躯干轴下进行，输出时使用当前姿态转到传感器轴，避免直接混合不同历史姿态的局部分量。时间窗口和低通造成的延迟仍然存在。

## 调用

configs/virtual_flange_sensor.json 提供双臂工具安装变换，目前采用用户选定的官方组件安装坐标。它还没有完成实测标定，也不能据此宣称已与原训练传感器观测完全等价。

```python
import json
from pathlib import Path
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.dual_wrench import JointFeedback
from x2_kinematics.flange_sensor import VirtualFlangeSensorEstimator

cfg = json.loads(Path("configs/virtual_flange_sensor.json").read_text(encoding="utf-8"))
# 实机动力学参数需要核对；这里没有自动采用仿真电机参数。
dynamics = PinocchioDynamics()
sensor = VirtualFlangeSensorEstimator(
    dynamics,
    wrist_from_sensor=cfg["wrist_from_sensor"],
    sensor_convention=cfg["sensor_convention"],
    calibration_confirmed=cfg["calibration_confirmed"],
    window_s=0.005,
)

def on_joint_feedback(timestamp, q, dq, total_actual_joint_torque):
    result = sensor.update(JointFeedback(timestamp, q, dq, total_actual_joint_torque))
    if result is None:
        return None
    # 两行分别是 left/right；需核对它们与模型 master/slave 的对应。
    left_sensor_wrench, right_sensor_wrench = result.wrench
    return result.as_dict()  # 保留逐臂有效标志、符号、时间及标定状态
```

输入必须包含总实际关节驱动力矩，包括 PD 和额外前馈贡献。只有额外重力补偿指令不足以替代该反馈。用指令重建时仍必须标记 reconstructed。valid 只反映本次数值估计质量，不代表已完成标定或模型输入兼容验证。

## 与现有训练传感器输入的对齐

在相邻 dual_arm_peg_in_hole 工程中核实：

- envs/dual_arm_mujoco_env.py 的 get_ft_wrench() 读取局部坐标的原始 MuJoCo 支撑力/力矩。
- assets/robots/franka_emika_panda/dual_panda_high_fidelity.xml 中左右 ft_site 位于对应手部刚体原点，未额外设置 site 旋转。
- controllers/sensor_only_axis_bridge_v6.py 的 world_wrenches() 使用 -(local_wrenches-bias)，再旋转到世界轴。
- controllers/frozen_grasp_adapter_v51.py 的 measured() 另有去零、任务坐标转换和归一化。不同模型入口不能混用。

适配器提供两种显式符号：

| sensor_convention | 输出含义 |
|---|---|
| environment_on_robot | 环境施加给机器人的等效外载 |
| support_delta | 上述载荷整体取负，适配支撑反力变化量的符号 |

另外用带 0.4 kg 工具、偏移质心、旋转传感器的独立 MuJoCo 固定支撑模型核验：六轴正负加载均满足“原始传感器读数减同姿态基线 = -施加外载”。该检查仅验证符号，不能证明真实夹爪和整套观测已等价。

估计量相对机器人动力学模型定义。如果模型不含工具/工件质量，残差可能含它们的重力和惯性；如果已加入这些惯量，它们会由模型扣除。原始传感器、去零读数、载荷补偿读数是不同量。本接口没有自动生成或扣除工具基线，也没有自动完成原训练的去零和归一化，避免把这些步骤重复执行。

下一步接模型前，需要落实：左右角色映射、虚拟传感器相对 X2 法兰的位置和方向、工具质量/质心的建模边界、训练观测实际使用的符号/去零/归一化与历史采样周期。现有训练环境和策略文件未改动；输出 metadata 明确记录 policy_observation_compatibility_verified=False。

## 仿真与检查结果

入口：

```powershell
.\run_local.ps1 -Mode flange-wrench
```

六组预先指定测试共 42.6 s 物理仿真，全部通过；24/24 六轴正负方向检查正确。左右虚拟传感器采用不同的人工三轴安装旋转与非零平移。涵盖局部六轴脉冲、运动加载、躯干方向载荷投影、支撑反力符号、已有 TCP 偏移和 500 Hz 反馈。

局部坐标运动加载的力 RMSE：左 0.01897 N / 右 0.01668 N；加入假设反馈噪声后左 0.06176 N / 右 0.06061 N。加噪力矩 RMSE 为左 0.00456 N·m / 右 0.00353 N·m。

检查记录：reports/flange_sensor_local/测试报告.md。全部 37 项单元测试通过，其中新增 9 项包括原点平移、旋转、虚功守恒、当前姿态转换、已有 TCP 偏移、左右配置和 MuJoCo 原始传感器符号。

这仍是匹配 URDF、固定腰腿/底座的开发仿真，真实 OmniPicker 和工件惯量未标定，不等同于实机测力精度或策略装配成功率。
