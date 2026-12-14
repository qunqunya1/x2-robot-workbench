# 双臂笛卡尔阻抗：关节力矩接口

已实现 DualArmCartesianImpedance，核心文件 x2_kinematics/cartesian_impedance.py。输入双臂关节角/速度和末端目标位姿，输出目标关节角、每关节 Kp/Kd、额外力矩。没有机器人网络或SDK发送代码。

## 控制规律和坐标

末端表现为位姿弹簧和阻尼，刚度及阻尼的六个分量分别可设。当前实现采用机械臂自身的等效惯量，没有额外指定期望笛卡尔质量矩阵或惯量整形。

```text
e = [p_des-p, Log(R_des R_current^T)]   # torso_link axes
V = J(q) dq
W = K e + D (V_des - V)
tau_task = J(q)^T W
tau_total = tau_task + tau_null + g(q) - Kd_joint dq
```

实现中先将误差和速度转到“目标末端姿态的轴向”，按配置的对角K/D计算弹簧阻尼力，再旋回torso_link，交给同一参考点/轴向下的雅可比。位置与姿态、线速度与角速度的排列均为前3项线性、后3项角向。姿态误差使用旋转向量，不是欧拉角直接相减。

| 量 | 单位 |
|---|---|
| 平移刚度 Kx/Ky/Kz | N/m |
| 旋转刚度 Krx/Kry/Krz | N·m/rad |
| 平移阻尼 Dx/Dy/Dz | N·s/m |
| 旋转阻尼 Drx/Dry/Drz | N·m·s/rad |
| 关节 Kp/Kd | N·m/rad、N·m·s/rad |

K/D可以给长度6的数组（双臂共用）或2×6数组（左右分别设置）。模型pose()/jacobian()所用的点就是控制点，必须与目标位姿一致。当前仿真使用OmniPicker安装原点，尚未替换成标定后的指尖抓取TCP。虚拟传感器原点与实际控制TCP应在应用中分别配置。

## 对应你提供的固件接口

固件关系按你提供的定义建模：

```text
motor_torque = Kp*(q_target-q) - Kd*dq + torque_extra
```

本控制器返回 Kp=0，q_target为当前关节角，Kd为配置的小关节阻尼；tau_task、重力和冗余自由度姿态维持项通过额外力矩实现。默认关节Kd=0.05，仿真用它验证接口，不是实机已调好的参数。

重力只加入一次。compute()可以传入你现有程序算出的gravity_torque_Nm，替代内置Pinocchio重力结果。对接时统一由控制器形成最终额外力矩，避免另一路重复叠加同一重力。

限幅针对“PD加额外力矩之后的总力矩”，再反算额外力矩。输出包括任务力/力矩限幅、逐关节总力矩限幅和valid/reasons。接入SDK的调用方需要处理无效结果；本模块只计算命令。

任务主控制不做逆运动学，也不需要末端外力估计反馈；雅可比将弹簧阻尼力映射成关节力矩。现有外力估计模块仍可供策略观测和接触监控，但须使用当前实际总驱动力矩。

冗余第七自由度使用动力学一致的零空间力矩投影，轻微维持初始肘部构型。当前刚度/阻尼范围只在本轮小角度仿真中验证。

## 调用示例

```python
import json
import numpy as np
from pathlib import Path
from x2_kinematics.model_config import selected_urdf
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.cartesian_impedance import DualArmCartesianImpedance

assembly = json.loads(
    (selected_urdf().parent / "manifest.json").read_text(encoding="utf-8")
)
# 本例先用官方工具安装原点。以后可换成标定好的控制TCP变换。
model = PinocchioDynamics(tip_from_tcp=assembly["wrist_from_tool_mount"])
controller = DualArmCartesianImpedance(
    model,
    stiffness=[300, 300, 150, 5, 5, 5],
    damping=[30, 30, 25, .7, .7, .7],
    q_rest=q_initial,  # 左7、右7；来自进入控制前的关节反馈
)
targets = {side: model.pose(q_initial, side) for side in ("left", "right")}

# 每次高频反馈到来后，用同一时刻的q/dq计算：
command = controller.compute(
    q, dq, targets,
    # gravity_torque_Nm=your_existing_g_q  # 可选：你已有的重力结果
)
# command.q_target_rad / kp / kd / torque_extra_Nm 对应固件四类输入。
# 发送前须由调用方检查 command.valid；此示例不包含SDK发送。
```

这是计算接口示例，q_initial/q/dq由实际反馈提供。目标位姿在torso_link中定义，默认期望速度为零；运动目标可提供2×6的desired_twist_torso。

实机尚需核实固件是否允许Kp=0、小Kd和持续额外力矩控制，以及实际反馈/命令更新频率、延迟和TCP。仿真时间步与更新率不代表Windows通信已具备实时保证。

## 仿真结果

五组共38 s物理仿真全部通过：自由位姿跟踪、150 N/m和600 N/m的受力让位/释放、混合六维加载/释放、250 Hz控制更新。内环和物理积分均为1 kHz，250 Hz案例使用额外力矩零阶保持和高频关节阻尼。

2 N恒定外力下，150 N/m的位移约13.33 mm，600 N/m约3.33 mm，300 N/m且250 Hz更新时约6.67 mm；撤载后均回到目标附近。六维静态位移与F/K、M/K预测一致。没有运行中直接写入关节位置、意外接触或力矩饱和。

采用匹配URDF、固定腰腿/底座和固定夹爪开度，沿用两对机械腕部内部碰撞过滤；未验证真实插头插座接触、实机精度或任意参数下的稳定性。

新增六项控制器测试通过，全部50项单元测试通过。结果见 reports/cartesian_impedance/summary.json 和 测试报告.md。

在工程目录重跑：

```powershell
.\run_local.ps1 -Mode cartesian-impedance
```
