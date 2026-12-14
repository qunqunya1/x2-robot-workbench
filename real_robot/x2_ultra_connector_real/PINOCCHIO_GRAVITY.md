# Pinocchio 安装、重力补偿与独立引擎仿真

日期：2026-10-29。已在 Windows 本机实际安装并运行 Pinocchio 4.1.0，物理仿真为 MuJoCo 3.13.0。本轮没有连接或移动真实机器人。

## 已安装的独立环境

- 环境：`C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env`
- 管理器：同级的 `micromamba.exe`，未对系统 shell 做全局初始化。
- Python 3.10.22；Pinocchio 4.1.0；MuJoCo 3.13.0；NumPy 2.2.6；SciPy 1.15.2。
- 原 `dual_arm_peg_in_hole/.venv` 训练环境没有安装或升级包。
- 版本与包来源记录：`configs/pinocchio_runtime.json`。
- Windows Conda 精确包清单：`configs/pinocchio-conda-explicit.txt`；顶层 Conda/Pip 配置：`configs/environment-pinocchio.yml`。

Pinocchio 使用官方文档列出的 Conda 安装路线，通过 Conda-forge 获取 Windows 构建。没有把 PyPI 上同名但用途不同的 `pinocchio` 测试工具包装进环境。

## 运行

在工程根目录打开 PowerShell：

```powershell
# 重力矩、质量矩阵、位姿与雅可比的交叉核对
.\run_local.ps1 -Mode pin-check

# 三种姿态的重力补偿开关对照，以及六维外力估计仿真
.\run_local.ps1 -Mode pinocchio
```

第二个命令会创建新的时间戳结果目录，保留已有试验。当前已完成的一轮在 `reports/pinocchio_gravity_wrench`。

无需手动激活环境；入口通过 micromamba run 启动独立环境。若要在其他 Windows 电脑重建，可先按官方方式准备 micromamba，再用 `configs/environment-pinocchio.yml` 创建环境；本机的绝对路径不是跨设备部署配置。

## 重力补偿实现

`x2_kinematics/pinocchio_backend.py` 从 URDF 文本构建模型，锁定腰、腿和头部关节。外部数组顺序固定为左臂七关节、右臂七关节，内部按名字映射，不依赖 Pinocchio 的隐含索引。

- `gravity(q)` 调用 `pin.computeGeneralizedGravity()`。
- `terms(q, dq)` 调用 CRBA、nonLinearEffects，输出质量矩阵和非线性项。
- `inverse_dynamics(q, dq, ddq)` 调用 RNEA。
- `pose()` / `jacobian()` 计算躯干系下腕部或配置 TCP 的位姿和雅可比。

`x2_kinematics/gravity_compensation.py` 提供可独立调用的补偿模块：

```python
import numpy as np
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.gravity_compensation import GravityCompensator

dynamics = PinocchioDynamics()
compensator = GravityCompensator(dynamics)

# q_current 是同步反馈的左右臂 14 个关节角，单位 rad
tau_extra = compensator.compute(q_current)
```

tau_extra 对应用户所说的额外力矩输入；目标关节角、各关节 Kp/Kd 仍独立配置。按本轮约定，机器人侧执行：

`tau_total = Kp*(q_target-q) - Kd*dq + tau_extra`

其中目标速度暂定为零。前馈力矩是抵消重力所需的驱动力矩，因此直接使用模型算出的 g(q)，不额外取负号。此符号已经在 MuJoCo 中实际验证。

如需检查一组完整阻抗指令，可用：

```python
packet = compensator.command(q_current, dq_current, q_target, kp, kd)
print(packet.as_dict())
```

它返回目标角、PD、重力前馈及预测总力矩，并标记关节范围和预测饱和；不实现机器人下发。限幅必须考虑 PD 与前馈之和，不能只对重力项限幅后当作整个控制安全。

## 重力补偿测试

三种初始姿态各运行两个独立试验：同一 q_target、同一组每关节 PD，只将 tau_extra 在 0 与 Pinocchio g(q) 之间切换。每回合 3 s，物理积分 1 kHz，前馈刷新 50 Hz，无外部载荷。

未补偿时，末端需要通过位置偏差产生 PD 力矩来平衡重力，因此产生约 15.7–16.0 mm 的位移；补偿后在匹配模型的静态仿真中维持初始位置。详细逐臂值见报告和原始 NPZ。

本轮对照隔离了额外重力项，没有为未补偿组另选更弱的 PD。补偿组记录到零位移是理想模型、理想力矩执行器和无扰动静止条件的结果；不代表实机零误差或经过精度标定。

## 六维外力估计测试

MuJoCo 负责施加载荷与物理积分，Pinocchio 独立负责重力、动力学和雅可比。可部署估计分支不读取 MuJoCo 真实加速度或外载真值；只有明确的 oracle 诊断通道使用仿真加速度和 MuJoCo 模型。

沿用上一轮三组试验：六轴正负静态载荷、无外载运动、运动中的混合六维外载。主分支仍采用同步的过去 5 ms 力矩窗口和 10 Hz 输出滤波。三组均通过原先 0.15 N / 0.015 N·m 的评价窗口 RMSE 判据，记录全部瞬态误差。

运动混合外载时，理想反馈的力误差 RMSE 约 0.0158 N、力矩误差 RMSE 约 0.000707 N·m；加入明确配置的模拟噪声后，分别约 0.0596 N、0.00317 N·m。这些数值不是实机传感精度。

## 交叉验证

`tools/validate_pinocchio.py` 对 48 组关节姿态进行两个引擎的核对，并以倾斜腰姿态下的势能数值梯度核对重力。结果保存为 `reports/pinocchio_validation/validation.json`。

本轮两引擎重力矩最大差异约 4.4e-15 N·m，质量矩阵最大元素差异约 9.8e-9 kg·m²，正解和雅可比与原解析实现一致。两个引擎读取的是同一份 URDF，因此它验证程序实现一致性，不验证 URDF 质量参数与真实机器人一致。

## 模型与实机的边界

- 本版手臂模型将腰部固定在指定参考角；默认是零。腰部倾斜时重力会改变，不能只更新 14 个手臂角而继续使用过期腰姿态。连续运动腰部还需要相应的基座/全身动力学处理。
- 尚未加入标定的 OmniPicker、转接件和工件质量/质心。没有将原机器人模型外观中的手部直接视为实际夹爪负载。
- 为与前一轮模拟器一致，外力估计后端显式补充了 0.005 kg·m² 转子惯量与 0.03 N·m·s/rad 黏性阻尼；它们是仿真假设，不是从 X2 实机辨识得到的参数。重力计算不受这两个运动项影响。
- 反馈频率、时间戳、内部增益、力矩含义和限幅尚未核实。现有重力补偿程序没有被覆盖；新模块是本地参考实现。

依据：[Pinocchio 官方安装说明](https://stack-of-tasks.github.io/pinocchio/download.html)、[Windows Conda-forge 构建](https://anaconda.org/conda-forge/pinocchio)、[官方 Python 动力学接口示例](https://github.com/stack-of-tasks/pinocchio/blob/devel/bindings/python/pinocchio/robot_wrapper.py)。
