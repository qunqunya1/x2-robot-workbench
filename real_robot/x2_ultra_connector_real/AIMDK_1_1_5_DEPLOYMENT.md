# X2 Ultra 1.1.5：重力补偿与双臂法兰六维力接入

2026-10-30：已在用户的 `x2-xlq-dev` 容器中部署并完成 SDK 验证和实机只读运行。重力补偿指令生成与发布路径已编写；没有执行力矩下发、机器人模式切换或运动示例。装配策略和笛卡尔阻抗尚未接入此实机节点。

## 代码与环境

| 内容 | 位置或版本 |
| --- | --- |
| 容器内项目 | `/workspace/projects/x2_arm_runtime_115` |
| 宿主机对应目录 | `/home/agi/xlq-dev/projects/x2_arm_runtime_115` |
| 独立 Conda 环境 | `/home/dev/miniconda3/envs/xlq-arm-115` |
| 运行库 | Python 3.10.22、Pinocchio 4.1.0、NumPy 2.2.6、SciPy 1.15.2 |
| ROS / SDK | 复用容器 ROS 和 `/workspace/sdk/install`，实际导入、序列化通过 |
| 固件登录版本 | `release-lx2501_3_t2d5-soc1-v1.1.5` |
| 配套 SDK 自报版本 | `aimdk v0.0.0-g14fe2e8`，与固件版本编号含义不同 |
| 机载日志 | `/workspace/logs/arm-runtime-115` |

本地 `x2_kinematics/aimdk_bridge` 是源码镜像。机载包包含所需动力学模块、完整模型 URDF、配置和接入测试，不包含仿真渲染网格、MuJoCo 或训练模型。依赖定义见 `configs/environment-arm-115.yml`，机载精确包列表见验证记录中的 `environment-explicit.txt`。

依据机上的 `src/py_examples/py_examples/motocontrol.py`、C++ 示例和生成的消息类型核对接口，没有运行示例。原始文件摘录及 SHA256 在 `sdk_reference/robot_1_1_5/receipt.json`，实际生成消息和序列化结果在 `reports/aimdk_bridge_115/onboard/sdk_contract.json`。SDK 本身未修改或重新编译。

## 只读运行

在机器人 SSH 终端进入自己的容器后执行：

```bash
~/xlq-dev/container/enter.sh
cd /workspace/projects/x2_arm_runtime_115
bash run_observe.sh --duration-s 10
```

不指定时长会持续观察，Ctrl+C 退出。`run_observe.sh` 固定为 `observe`；该模式不创建 `/aima/hal/joint/arm/command` 发布器。需要保存诊断时，用一个尚不存在的文件，例如 `--log /workspace/logs/arm-runtime-115/my-observe.jsonl`。日志用独占创建，避免覆盖之前的实验。

重新核验 SDK 类型且不启动 ROS：

```bash
source /workspace/container/env.sh
/home/dev/miniconda3/bin/conda run --no-capture-output -n xlq-arm-115 \
  python -m x2_kinematics.aimdk_bridge.node --check-sdk
```

## 接口和计算

订阅 `/aima/hal/joint/arm/state` 和 `/aima/hal/joint/waist/state`。按消息中的关节名重排为左七、右七；完全空名称才采用 SDK 示例的固定顺序，并明确记录。检查关节/组错误码、有限数值、时间戳、新鲜度和速度。实机 `meas_stamp` 为零，使用有效的 `header.stamp`。

使用包含双 OmniPicker 惯量的 X2 Ultra 完整模型，根据当前双臂及腰部角度计算双臂重力矩。末端运动学仍以 `torso_link` 表达；重力方向计算包含腰部姿态。当前假设骨盆固定、竖直且有支撑，腰部接近静止；没有使用 IMU 补偿骨盆倾斜、底座加速度或腰部加速度。

SDK 电机输出对应：

```text
tau = stiffness * (position - q) + damping * (velocity - dq) + effort
```

重力模式的目标速度为零、目标位置取首次反馈，额外力矩从当前测得总力矩对应的附加项平滑过渡到重力项。包括逐关节 PD、重力比例、额外/总力矩限幅、反馈超时和锁存故障。默认只读，配置中物理基座、力矩反馈含义和控制权确认均保持 false；机载 SDK 检查仅将 `actual_onboard_sdk_verified` 写为 true。没有自动停止原生 MC 或抢占控制权。

估力使用真实 `JointState.effort`，通过窗口速度变化估计惯性项，结合 `M`、非线性项及 `J` 解算等效外载荷。变换参考点并旋转为**各臂配置的虚拟法兰局部坐标**，顺序 `Fx,Fy,Fz,Mx,My,Mz`，单位 N、N·m。转换和符号说明见 `FLANGE_SENSOR.md`。不能把“额外下发的重力矩”作为完整的测得驱动力矩。

诊断发布在 `/xlq/x2/gravity_wrench/status`。仅在物理与法兰标定条件确认、且对应臂数值有效时，才发布 `/xlq/x2/wrench/left` 和 `/xlq/x2/wrench/right` 的 `WrenchStamped`。默认配置下只保存诊断预览；这不等于模型已获得可用力觉。训练传感器的坐标、符号、去皮/载荷补偿、滤波和延迟仍需逐项对齐。

## 已完成验证及限制

- Windows 完整 63 项单元测试通过；机载 aarch64 接入层 13 项通过。覆盖实际模型数学、消息重排、时间戳/丢帧处理、限幅、故障锁存、平滑接管和只读零指令路径。
- 真实 SDK 的消息构造、序列化与反序列化通过；未初始化 ROS 或发布电机指令。
- 首次 12 秒只读计算 304 个窗口。最终版本 10 秒只读接收 1359 条手臂反馈，计算 297 个窗口，标准力消息发布 0 条；自己的硬件命令发布器列表为空，电机指令为零。
- 最终运行有 236 次采样间隔超出 10 ms 等时间连续性拒绝，估计器已重置并重新预热。当前不是持续 250 Hz 的验证结果；`command_hz=250` 是计划的定时器配置。后续需优化处理和测量端到端时延，再进行闭环接入。
- 当时左臂姿态接近伸直，示例归一化条件数约 171，超出 100 阈值，已标为 `poor_observability`；右臂约 88。数值能求解不代表六维各方向均准确，未进行已知载荷精度标定。
- 用户确认当前为零力矩模式，可被动略越规划限位。观察模式继续计算并输出 `outside_urdf_planning_limits` 提示，不将小幅越限本身作为估力无效依据。重力输出路径仍执行模型限位检查。
- 部分典型反馈：左肩 roll 约 -0.123 rad、右肩 roll 约 0.124 rad，模型规划范围分别下界 -0.061、上界 0.061；腰 pitch 约 0.3491 rad，模型上界 0.314。未自动扩大模型或控制限位。

干净退出/可捕获故障时，若曾下发指令，程序尝试用最后测得位姿和独立 PD 保持 0.4 秒。这是尽力动作，无法覆盖网络中断、SIGKILL 或断电。厂家低层接口无命令超时保护，停止进程不能视为撤销上一条指令。相关接口说明：[厂家关节控制文档](https://x2-aimdk.agibot.com/en/latest/Interface/control_mod/joint_control.html)。

接下来的实机步骤是核对已知载荷下的 `effort`、对齐训练传感器原点/轴向/去皮定义，并在合适姿态测六维可观测性；然后另行授权进行有支撑的重力补偿试验。本次没有验证实机补偿效果、插接接触力精度或整套装配成功率。
