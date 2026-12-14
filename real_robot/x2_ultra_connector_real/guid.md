# X2 Ultra 连接器识别、网页控制与双臂抓取指南

更新日期：2026-11-02。本文以当前源码和已保存的实机记录为准；早期文档中的“尚未部署”属于当时记录。

实机迁移的逐模块状态、实际到达阶段及后续待办，见 [REAL_ROBOT_MIGRATION_STATUS.md](REAL_ROBOT_MIGRATION_STATUS.md)。

共享网页控制从容器创建到实机部署的完整步骤，另见 [GitHub部署指南](https://github.com/qunqunya1/x2-ultra-arm-control/blob/main/DEPLOYMENT.md)。该页包含Docker/Podman创建、独立SDK编译、Conda/ROS/DDS衔接、只读检查、实机本机配置及电脑转发命令；本页保留本项目私有环境位置与抓取研究状态。

## 1. 项目目的与当前状态

本项目将原 Panda 工程中的连接器感知、点云配准和抓取方法迁移到灵犀 X2 Ultra，使用原厂 OmniPicker、头部 RGB-D，以及关节力矩估算的末端六维力。工件为 DT06-6S / DT04-6P。

当前完成情况：

| 模块 | 当前情况 |
| --- | --- |
| 双臂反馈、关节控制、重力补偿 | 已接入实机并执行过运动 |
| 笛卡尔阻抗、手动拖拽、夹爪开度控制 | 已部署并做实机调试 |
| 头部 RGB-D、YOLO、工件点云与标准点云配准 | 已在真实图像上运行 |
| 右臂到插座预抓取点 | 有完成记录：位置误差约 5.50 mm、姿态误差约 1.56° |
| 一次初始识别、随后自动执行双臂抓取 | 程序入口和阶段衔接测试已完成，完整实机双抓尚未成功验证 |
| SAC 插装策略在 X2 上的完整迁移 | 当前抓取入口未包含这一环节 |

**当前机器人状态：按用户要求，控制程序已正常退出，专属容器 `x2-xlq-dev` 已关闭。本文和 GitHub 更新不需要启动机器人。**

## 2. 代码、环境与资源边界

| 用途 | 位置 |
| --- | --- |
| 本地完整工程 | `C:/Users/xlqyyds/Desktop/开题报告/程序/x2_ultra_connector_real` |
| 本地网页控制 Git 工作区 | `C:/Users/xlqyyds/Desktop/x2_control_source` |
| 网页控制 GitHub | <https://github.com/qunqunya1/x2-ultra-arm-control> |
| SSH 入口 | `agi@10.0.1.41` |
| 专属容器 | `x2-xlq-dev`，标签 `dev.owner=xlq` |
| 机载专属根目录 | `/home/agi/xlq-dev/`，容器内 `/workspace` |
| 机载控制工程 | `/workspace/projects/x2_arm_runtime_115` |
| 机载感知接入工程 | `/workspace/projects/x2_grasp_transfer_20261031_v2/programs/x2_ultra_connector_real` |
| 独立 SDK | `/workspace/sdk` |
| 机载 Python | `/home/dev/miniconda3/envs/xlq-arm-115/bin/python` |
| PC Pinocchio/MuJoCo Python | `C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env/python.exe` |
| PC YOLO Python | 相邻工程 `../dual_arm_peg_in_hole/.venv/Scripts/python.exe` |

机器人是共享开发环境。修改前核对容器标签；只写本项目目录，不修改他人的容器、宿主机系统或固件 SDK，不执行全局清理。密码通过 SSH 交互输入，不写进代码、指南或日志。

网页控制仓库是可分享的控制子工程，包含动力学模型和网页资源。完整抓取工具、原 Panda 研究代码、个人训练权重和实验数据位于本地完整工程；GitHub 下载的控制子工程不能直接代替完整抓取工程。

## 3. 数据与动作流程

```text
头部同步 RGB-D + 同时刻头/腰/臂编码器
  → YOLO 检出插头和插座，生成二维区域
  → 厂家 RGB-D 内参/TF + URDF 编码器变换
  → 提取工件点云，估计桌面并去除桌面点
  → 与标准观测点云配准，得到物体六维位姿
  → 依据点云几何选择夹持点，求双臂 IK 与接近路径
  → 缓存初始场景和目标
  → 插座侧：接近 → 笛卡尔精调 → 开爪 → 下降 → 闭爪 → 抬升5mm
  → 按实时双臂关节状态重新规划另一侧
  → 插头侧执行同样流程
  → 保存动作与夹爪反馈，另外确认实物是否被抓起
```

YOLO 提供二维检测/分割区域；物体六维位姿来自点云配准。当前实机准备入口先由观测点云PCA产生两组位姿先验，再调用原Panda v187配准工作进程。该进程首次求解会生成先验多尺度ICP、质心初始化的偏航/滚转搜索ICP、FPFH＋RANSAC＋多尺度ICP候选，按可见几何评分选择。当前入口为每组PCA先验新建工作进程，因此首次求解分支会执行。最近一轮插头选中FPFH_RANSAC_multiscale_ICP，插座选中centroid_seeded_yaw_roll_ICP。标准参考为已有仿真深度观测点云，实测标准点云模板仍待补充；此前仅概括PCA与精配准不完整。

**每轮只在最初识别一次。** 机械臂运动遮挡工件后继续使用缓存目标，不反复运行 YOLO 和配准。腰部编码器可用于重新表达缓存坐标；这不属于重新视觉识别。缓存假设工件没有被移动、骨盆支撑位置固定，头部碰撞几何沿用初始配置。重新摆放工件、改变支架位置或重新开始新场景时，应建立新的初始观测。

抓取侧别依据观测位置及可达性选择，不能将“画面左边”直接写成“机器人左臂”。最近一次场景为画面左侧插座由右臂抓取，画面右侧插头由左臂抓取。

## 4. 相机、坐标与末端定义

- 相机使用 URDF 中的头部 RGB-D 安装关系。最近实测流为 **1280×720**；运行时读取实际 CameraInfo 和图像尺寸，不按口述分辨率写死内参。
- 厂家 SDK/ROS 内参及 RGB 与深度之间的 TF 可读取；它们不等同于实测手眼标定。
- `T_A_B` 将 B 系坐标转换到 A 系，位置单位 m，关节角和旋转向量单位 rad。
- 控制和点云目标主要在 `torso_link` 下表达。固定支撑的 `pelvis` 用于保存场景坐标关系。
- 网页显示的法兰位姿采用配置的控制法兰原点；抓取中心另有工具偏置。
- 本轮实机试验经用户认可，采用沿配置工具局部 +Z 的 **145 mm** 夹持中心偏置。此值尚未实测标定。
- 网页 XYZ/RPY 使用 mm/°，四元数显示顺序 xyzw。笛卡尔滑条增量相对于本次接管时捕获的法兰局部坐标系，旋转滑条是旋转向量。

重要配置：`configs/active_robot_model.json`、`configs/virtual_flange_sensor.json`、`configs/joint_panel.json`。机载另有 `configs/aimdk_panel_live.json`，包含本机经过确认的设置。不要用本地通用配置整份覆盖它。

## 5. 网页控制的运行方法

以下是以后恢复调试时的操作说明，本次编写文档不执行这些启动命令。

完整工程在 PowerShell 中：

```powershell
cd 'C:/Users/xlqyyds/Desktop/开题报告/程序/x2_ultra_connector_real'
.\open_robot_panel.ps1
```

该入口通过 SSH 调用本项目的机载启动脚本并转发本地端口，网页地址为 <http://127.0.0.1:8765/>。启动后端时先观察，点击网页“启动实机控制”才从实际角度接管。先核对现场支撑和控制权；机器人开机、容器运行、网页可访问、手臂已接管是不同状态。

| 参数 | 用途 |
| --- | --- |
| `-ReadOnly` | 只读显示，禁止网页接管 |
| `-AttachOnly` | 已有后端时，仅建立 SSH 转发 |
| `-Demo` | 本机数值演示，不连接机器人 |
| `-Port 8767` | 使用另一个本地/远端一致端口 |
| `-NoBrowser` | 不自动打开浏览器 |

独立的 GitHub 控制子工程使用 `run_panel.sh` 启动后端、`connect_panel.ps1 -RobotHost '<user>@<robot-ip>'` 建立转发；其默认机器人确认项和笛卡尔实机开关未启用，应按实际接收平台配置。

### 手动摆放双臂

网页选择笛卡尔阻抗，启动后开启“双臂拖拽”。拖拽时保留重力补偿与关节阻尼，撤除末端恢复任务；关闭拖拽时捕获当前位置，建立新的保持目标。准备自动抓取前停止拖拽、释放网页控制归属，并确认人手和临时支撑不阻挡路径。

“保持”仍会输出保持指令；关闭 SSH 转发也不一定关闭机载后端。重启后端会短暂中断重力补偿，应先可靠支撑双臂。暂停并关闭容器前，应先让本项目后端正常退出，再仅停止 `x2-xlq-dev`。

## 6. 当前控制参数与判断条件

11 月 2 日重启实例 `panel-web-20261102-r4` 已回读确认以下机载参数：

| 项目 | 数值或行为 |
| --- | --- |
| 关节 Kp，每臂7个 | `[40,60,60,50,30,30,30]` |
| 关节 Kd，每臂7个 | `[4,6,6,5,2.5,2.5,2.5]` |
| 笛卡尔平移/旋转刚度 | 2500 N/m、2 N·m/rad |
| 笛卡尔平移/旋转阻尼 | 12 N·s/m、0.25 N·m·s/rad |
| 任务力/力矩限幅 | 8 N、0.6 N·m |
| 每次笛卡尔参考偏移范围 | 各平移分量±30 mm，各旋转向量分量±10° |
| 笛卡尔目标平移/旋转限速 | 0.01 m/s、0.05 rad/s |
| 网页控制循环 | 50 Hz，独立于浏览器刷新 |
| 接近阶段预抓取位置误差6mm停机 | 已按用户要求删除，误差继续记录 |
| 接近/下降前姿态条件 | 原3°条件仍存在 |
| 几何监督接近路径 | 使用实测关节与扫掠几何，原4mm间隙 |
| 抓取过程的估算外力停机 | 本轮使用显式诊断模式，不以估算力中止 |

笛卡尔控制将位姿弹簧和阻尼经 `Jᵀ` 转为关节力矩，加入重力补偿及关节阻尼；SDK 关节 Kp 为0。估算外力供显示和诊断，不作为这一阻抗控制器的力闭环输入。

### 腰部和骨盆运动判断

`panel_waist_motion_guard_enabled=false` 已在 r4 机载实例中生效：腰部速度、相邻角度小变化和等待静止条件不再据此中止网页控制。`panel_base_motion_guard_enabled=false` 则对应骨盆 IMU 运动指标不拦截。这两个开关作用不同。

腰部/IMU 反馈缺失、过期、非法数值以及其余关节和指令检查继续处理。关闭运动判断不增加基座或腰部加速度动力学补偿；重力仍按当前编码器和 IMU 姿态计算。独立旧重力入口默认保留自己的腰部运动检查。

关闭原因有实际数据：约84秒记录里，腰部偏航角总变化约0.044°，速度反馈短时达到0.0366 rad/s，超过原0.03 rad/s门槛，超限记录跨度约44ms。不能仅据此判断硬件故障，也不能确定全部来自传感器噪声。

## 7. 一次识别、自动双臂抓取入口

入口为 `tools/run_dual_grasp_once.py`，详见 [DUAL_GRASP_ONCE.md](DUAL_GRASP_ONCE.md)。PC 主进程需要 Pinocchio、MuJoCo、NumPy、SciPy，YOLO 在已有视觉环境的子进程里运行。

默认只准备初始目标，不下发动作：

```powershell
$env:PATH='C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env/Library/bin;C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env;'+$env:PATH
& 'C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env/python.exe' -B tools/run_dual_grasp_once.py --output reports/dual_grasp_new_run
```

以后现场就绪、网页后端无故障且无人持有控制权时，实际动作需要显式添加：

```text
--execute --estimated-force-diagnostic-only
```

可选 `--capture <初始采集目录>`，对该数据识别一次；或 `--cache-root <既有运行目录>`，显式复用已识别场景。输出目录必须是新目录。无需人工逐阶段发指令；任一阶段失败即停止，不自动清故障、不自动重试。创建本轮输出目录下的 `ABORT` 文件可请求终止执行阶段。

动作完成与抓到工件分别记录：`execution_completed=true` 表示动作序列完成，`object_grasp_success=null` 表示实物结果待确认。夹爪闭合反馈本身不能证明工件已被抓起。

## 8. 相机预览、YOLO 与记录

网页的 RGB-D 预览可在未接管手臂时运行。RGB 单帧按钮保存原始彩色图；普通预览中的 RGB 与深度分别显示，不代表二者同步或完成像素对齐。抓取专用 `grasp_rgbd_capture.py` 另行保存同步 RGB-D、内参和关节时间戳，供三维感知使用。

YOLO 调试页通常位于 <http://127.0.0.1:8774/>：

```powershell
.\start_yolo_preview.ps1 -Python '<YOLO环境的python.exe>' -Model '<训练权重best.pt>'
```

它在电脑上读取网页相机帧，不给机器人下发运动。权重和训练数据不包含在 GitHub 控制仓库中。

## 9. 关键源码和实验材料

| 路径 | 用途 |
| --- | --- |
| `x2_kinematics/aimdk_bridge/dashboard.py` | 网页服务、控制状态、ROS接入 |
| `joint_panel_control.py`、`cartesian_panel_control.py` | 两种网页控制状态机，位于上述目录 |
| `runtime.py`、`base_monitor.py` | 反馈、腰部策略、IMU与重力方向 |
| `camera_stream.py`、`panel_assets/` | 相机进程和网页资源，位于上述目录 |
| `tools/prepare_direct_grasp_v1.py` | 实测工件点云、桌面处理和配准 |
| `tools/plan_table_aligned_grasp_v1.py` | 桌面方向抓取姿态与IK |
| `tools/plan_real_coarse_approach_v1.py` | 原方法的接近路径规划 |
| `tools/live_grasp_geometry.py` | 接近阶段实测/扫掠几何监督 |
| `tools/execute_real_grasp_v1.py` | 接近、精调、夹取与抬升执行 |
| `tools/run_dual_grasp_once.py` | 单次识别与自动阶段衔接 |
| `reports/dual_grasp_20261102_boot3_v2/` | 最近一轮初始观测、运动与故障材料 |
| `restart_r4_verified_state.json` | 上述目录下的重启参数回读 |
| `waist_fault_analysis.json` | 上述目录下的腰部超限统计 |

此前完整双臂抓取没有成功，主要记录包括估力误拦截、旧关节路径直线门槛、腰部判断停机及控制跟随误差；应逐条看实际记录，不能把全部失败归因于配准。

后续优先验证：保持单次观测的完整双抓、实测手眼和TCP、抓持后的相对滑移、开指包络及夹持工件几何、末端力估计校准。进一步移植 SAC 前，应先明确观察量、坐标、动作与阶段权限，并分别报告抓取和插装的实机结果。
