# X2 Ultra 汽车连接器装配工程：本地笛卡尔控制验证

**2026-11-02 当前总指南：[guid.md](guid.md)。** 已完成实机网页控制、单帧感知及右臂预抓取接近；自动双臂抓取入口已接好，完整双抓尚未成功验证。腰部运动停机判断已按用户要求关闭并在r4实例回读确认。当前控制后端和专属容器均已按用户要求关闭。下文保留历次开发记录，以总指南中的当前状态为准。

[实机迁移进度汇总](REAL_ROBOT_MIGRATION_STATUS.md)：逐项区分实机验证、仅完成代码/仿真验证和未迁移部分。

2026-10-31 实机抓取接入已部署到xlq专属目录，实测读取厂家内参/TF、同步RGB-D与关节反馈，完成YOLO识别和1422/2025点的两工件真实点云提取。经用户授权执行左空爪10%张开及左臂1mm上移测试；夹爪通过，小步跟随未确认成功，试验后另记录一次反馈时间戳故障。完整抓取尚未执行，TCP/外参验证、实测标准模板及控制跟随仍待补。见 [REAL_GRASP_TRANSFER.md](REAL_GRASP_TRANSFER.md) 与 `reports/real_grasp_onboard_20261031_v1/`。

2026-10-31 本地新增双臂拖拽开关与骨盆运动不拦截配置，149 项测试和双臂加载仿真通过，尚未部署本次改动。最新使用方式见 [JOINT_WEB_PANEL.md](JOINT_WEB_PANEL.md)。

胯部 IMU 倾斜重力补偿已接入网页后端；本地 88 项、机载接入与 IMU 38 项测试通过。支持配置范围内接近静止的倾斜吊挂，尚未执行真实运动。见 [IMU_GRAVITY.md](IMU_GRAVITY.md)。

新增电脑网页调试台：`./open_robot_panel.ps1` 从电脑建立 SSH 转发并自动打开只读网页；`-Demo` 可在本机数值仿真中测试双臂滑块控制和法兰六维力显示。实机控制通路已编写，本次未执行真实运动。见 [JOINT_WEB_PANEL.md](JOINT_WEB_PANEL.md)。

网页启动流程已更新：默认先观察，点击“启动实机控制”才检查并接管，无需终端 `-EnableControl`；`-ReadOnly` 禁止网页接管。检查不通过时显示具体条件并保持零指令发布器。尚未进行真实运动验证。

2026-10-30：已按机上 1.1.5 配套 SDK 示例编写重力补偿与双臂法兰六维力接入程序，并部署至 `x2-xlq-dev:/workspace/projects/x2_arm_runtime_115`。机载接入层 13 项测试和真实 SDK 消息检查通过，本地完整 63 项通过。已做实机只读反馈与诊断计算，未发布电机指令。使用方式、实际采样中断情况和标定条件见 [AIMDK_1_1_5_DEPLOYMENT.md](AIMDK_1_1_5_DEPLOYMENT.md)。

已纠正为Panda当前方法迁移：直接复用原六维配准、可见性评分、点云分位夹持点、关节规划与原阻抗控制定义，适配X2相机/本体/接近方向。首个原5mm抬升、2秒保持案例双抓取通过，抓后左侧姿态估计仍有约9.6°误差，真值显示工件在夹持中相对转动约10.4°，未进入插装。当前入口`./run_local.ps1 -Mode connector-grasp`，见[PANDA_METHOD_TRANSFER.md](PANDA_METHOD_TRANSFER.md)。

早期单独搭建的平面ICP＋预设抓姿原型5/5结果保留，**不属于Panda原方法迁移证据**。改用`./run_local.ps1 -Mode connector-grasp-prototype`重跑该原型，详见[GRASP_SIMULATION.md](GRASP_SIMULATION.md)。默认机器人模型及已有控制/估力模块未改。

双臂笛卡尔阻抗已实现：位姿弹簧/阻尼经雅可比映射为关节力矩，适配目标角＋关节PD＋额外力矩接口。五组动力学仿真和六项新增测试通过，全部50项单元测试通过；支持250Hz仿真控制更新。见 `CARTESIAN_IMPEDANCE.md`、`reports/cartesian_impedance/测试报告.md`，入口 `./run_local.ps1 -Mode cartesian-impedance`。

当前默认模型已替换为原版 X2 Ultra + 双 OmniPicker。用户确认 Ultra 与 Ultra-N 使用相同原厂夹爪并授权采用该组件；保留原版手臂，替换手形末端及惯量，并统一 FK/IK、重力补偿、力估计和仿真的模型选择。三姿态重力补偿、四组力估计、24 项方向检查和 44 项单元测试通过。仿真仅过滤两对腕部组件内部碰撞，外部障碍物检测已验证。入口为 `./run_local.ps1 -Mode omnipicker`；见 `OMNIPICKER_MODEL.md` 和 `reports/omnipicker_selected_v2/测试报告.md`。

当前完成：X2 Ultra 双臂正运动学、几何雅可比、带关节限位的局部位姿逆解，以及两臂同时求解的结果检查。先在本地把“关节角 → 末端位姿 → 笛卡尔目标 → 关节目标”打通。

另已完成固定底座的 MuJoCo 动力学跟踪仿真，包含关节目标插值、力矩伺服、简化碰撞监测和记录。结果见 `reports/cartesian_simulation/仿真测试报告.md`。

按用户提供的“目标关节角 + 每关节 PD + 额外重力补偿力矩”接口，另已完成六维末端力估计原型及仿真。说明见 `IMPEDANCE_WRENCH.md`；当前通过版本的结果在 `reports/wrench_impedance_window_v2`，首次动态估计失败的记录保留在 `reports/wrench_impedance_simulation`。

新增：已在独立 Windows 环境安装 Pinocchio 4.1.0，完成 Pinocchio/MuJoCo 交叉核对、独立重力补偿模块和三姿态补偿开关对照，以及 Pinocchio 后端六维力估计。入口为 `./run_local.ps1 -Mode pinocchio`；详见 `PINOCCHIO_GRAVITY.md` 和 `reports/pinocchio_gravity_wrench/测试报告.md`。

进一步完成：可持续接收时间戳关节反馈的 `DualArmWrenchEstimator`，包含逐臂六维输出与有效标志。九组扩展仿真、96 项静态方向检查和七项接口测试通过。入口为 `./run_local.ps1 -Mode dual-wrench`；调用方式见 `DUAL_ARM_WRENCH.md`，结果见 `reports/dual_wrench_streaming/测试报告.md`。

法兰传感器局部坐标输出已实现：`VirtualFlangeSensorEstimator` 同时转换参考点和轴向，支持显式支撑反力符号。六组新仿真、24 项方向检查和九项新增测试通过。入口为 `./run_local.ps1 -Mode flange-wrench`；见 `FLANGE_SENSOR.md` 与 `reports/flange_sensor_local/测试报告.md`。真实安装变换仍需标定，原训练策略的输入兼容尚未确认。

此前的离线阶段只进行本地仿真；新增机载接入层及其验证范围以上述 1.1.5 部署说明为准。

## 本地运行

在本文件所在文件夹打开 PowerShell：

```powershell
.\run_local.ps1 -Mode demo
```

左右臂各自从示例关节角出发，在躯干坐标系内移动 `[4, 0, 2]` mm，并绕躯干 Y 方向旋转 1°，输出逆解和误差。报告保存在 `reports/cartesian_demo.json`。示例关节角仅用于离线数值计算。

脚本直接复用相邻 `dual_arm_peg_in_hole/.venv` 的现有 Python，不安装或更改环境。

其他入口：

```powershell
.\run_local.ps1 -Mode inspect
.\run_local.ps1 -Mode validate
```

其中 validate 使用现有 MuJoCo 作独立正解/雅可比校验；核心运动学只使用现有 NumPy、SciPy 和 Python 标准库。

## 输入、坐标和末端定义

- 使用本机已有 `Downloads/X2_URDF-v1.3.0.zip` 中的 `x2_ultra.urdf`，复制来源和 SHA256 保存在 `models/provenance.json`。
- 对应原版 X2 Ultra；不能自动用于 Ultra -N 或其他结构版本。本机模型与实物的关节零位/结构对应仍需后续上机核对。
- 每臂七个角度的顺序为：肩 pitch、肩 roll、肩 yaw、肘、腕 yaw、腕 pitch、腕 roll。全部为 rad。
- 统一基坐标系为 **torso_link（躯干）**，不是地面/相机坐标系。本阶段不求解腰腿；外部坐标目标需先变换到躯干系。
- 默认末端为各自 **wrist_roll_link 原点**，还不是 OmniPicker 夹持中心。`configs/tool_frames.example.json` 提供腕部到 TCP 的变换配置模板，当前单位矩阵只作示例。
- 矩阵 `T_A_B` 把 B 系坐标转换到 A 系；位置单位 m，四元数顺序 `[w,x,y,z]`。
- 雅可比为 6×7，前 3 行为末端原点线速度，后 3 行为空间角速度，均在 torso_link 系表达。

## 在程序里调用

```python
import numpy as np
from x2_kinematics import ArmKinematics, cartesian_target

arm = ArmKinematics('models/x2_ultra.urdf', 'left')
q_current = [-.4, .7, .2, -1., .1, .1, .1]  # 离线示例；后续替换为实机反馈
current_pose = arm.fk(q_current)
target = cartesian_target(current_pose, [0.001, 0, 0], frame='base')
result = arm.ik(target, q_current)
if result.success:
    q_target = result.q_rad  # 本阶段只计算，不下发
else:
    print(result.reason, result.position_error_m, result.orientation_error_rad)
```

`frame='base'` 表示在 torso_link 系增加位移并左乘旋转；`frame='tcp'` 表示在当前工具系增加位移并右乘旋转。旋转输入是旋转向量 rad，不是欧拉角。

逆解使用当前关节角作为种子，在其附近通过阻尼最小二乘与回溯迭代，检查关节限位并限制解与种子的距离。七自由度存在多解，因此不要求解出的关节角与另一个已知解完全相同，而是验证最终位姿。局部未收敛不能证明目标全局不可达。

`IKOptions` 中的迭代步长、收敛容差和种子邻域是**数值求解参数**，不是机器人速度/精度保证。求解返回 success=false 时，q_rad 只是诊断候选，不能下发。

`solve_dual_arm()` 分别求两臂逆解，仅两者均成功才返回 accepted_q_rad；尚不包含两臂互碰、桌面碰撞和全身约束优化。

## 命令行小步与绝对位姿

使用当前已有解释器，例如在此目录执行：

```powershell
$pythonPath = '..\dual_arm_peg_in_hole\.venv\Scripts\python.exe'
& $pythonPath -m x2_kinematics step --side left --q -0.4 0.7 0.2 -1 0.1 0.1 0.1 --translation-mm 1 0 0 --frame base
```

绝对目标使用 `ik --target-json`，文件包含：

```json
{"frame":"torso_link", "position_m":[0.25,0.45,0.17], "quaternion_wxyz":[1,0,0,0]}
```

以上绝对目标只是字段示例，不保证在给定种子邻域可解。CLI 失败退出码为 2，accepted_q_rad 为 null。可通过全局选项 `--tool-json configs/tool_frames.example.json` 加载工具变换；用于实际夹爪前须替换为标定结果。

## 已完成的验证

`reports/local_validation.json` 保存实际结果：

- 10 项测试通过，包括输入有效性、关节边界、坐标增量约定、双臂单侧失败拒绝和不可达目标处理。
- 48 组正解/雅可比对比：使用 MuJoCo 独立 URDF 解析与运动学实现，覆盖左右臂、非零腰姿态、默认腕原点与一个人工工具偏移。两边使用同一份模型，不能据此证明 URDF 与实物一致。
- 20 组雅可比中心差分校验。
- 48 个由邻近合法关节角生成的局部目标全部求解成功，最大位置残差约 0.0043 mm、最大姿态残差约 0.00093°。
- 60 个连续小步笛卡尔目标全部求解成功。这里是位姿目标序列，没有时间参数化或实际执行。

这些误差只描述本地数值解算，不代表实机定位精度或装配成功率。

## 下一步

先接上实际 OmniPicker 的 TCP 与碰撞几何，再扩展关节速度/加速度约束、避碰规划和姿态选择。当前仿真已实现 50 Hz 逆解目标之间的关节插值和穿透检测；还不是完整避障轨迹规划器。最后接实机关节反馈与关节目标下发，复用已有重力补偿方案。完整装配模型与视觉在这条运动链路验证后接入。

## MuJoCo 动力学仿真

```powershell
.\run_local.ps1 -Mode simulate
```

默认创建新的时间戳结果目录，保留已有测试。也可以指定一个新的目录：

```powershell
.\run_local.ps1 -Mode simulate -OutputDirectory reports/my_cartesian_run
```

三条预定轨迹为：X 向 20 mm 的直线往返（同时带 Y/Z 小位移）、半径 12 mm 的平面圆轨迹，以及固定腕部位置的姿态变化（旋转向量主分量 5°）。每条轨迹运行 6 s，末尾保持 0.5 s。

仿真使用本机模型包自带的 `x2_ultra_simple_collision.urdf`，保留其碰撞形状，不添加接触排除列表。底座固定，腰、腿和头关节焊接，只运行 14 个手臂关节；原始外观网格也保留。简化碰撞形状与 OmniPicker 的实际结构仍有差异。

控制为 50 Hz 逆解目标、1 kHz 物理积分，使用模拟关节 PD 和模型偏置力矩前馈，力矩按 URDF effort 限幅。每条独立轨迹只在初始化时设置 qpos；之后通过 `mj_step` 运行，运行中不直接写关节位置。该模拟伺服没有辨识实机增益，不代表已有重力补偿程序的性能。

判据在 `protocol.json` 中保存：位置误差小于 1 mm、姿态误差小于 0.2°，无越限、穿透接触和力矩饱和。另有刻意重叠障碍物的反向检查，确认碰撞检测确实能触发。

首轮三项全部通过，最大位置误差约 0.050 mm、姿态误差约 0.014°。共记录 19,500 个物理步和 1,950 次左右臂逆解。详细逐臂结果、图表、MP4、GIF 与原始 NPZ 日志保存在 `reports/cartesian_simulation`。

本轮只验证腕部参考点的无接触跟踪，未验证机器人站立平衡、真实夹爪 TCP、工件抓持、外力估计或插头插座装配。

## 关节阻抗模式下的六维力估计

```powershell
.\run_local.ps1 -Mode wrench
```

使用现有环境重跑三组试验，自动生成新的结果目录。此入口与上面的笛卡尔轨迹测试分别运行；额外力矩只补偿重力，不使用完整运动偏置前馈。详细接口、残差符号、时间窗口和误差范围见 `IMPEDANCE_WRENCH.md`。
