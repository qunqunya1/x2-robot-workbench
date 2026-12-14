# X2 实机识别与抓取接入（2026-10-31）

用户确认实物仍为 DT06-6S / DT04-6P。本地适配后，已在用户的 `x2-xlq-dev` 容器部署独立工程 `/workspace/projects/x2_grasp_transfer_20261031_v1`，完成真实CameraInfo/TF读取、同步RGB-D与关节采样、两件工件识别及点云提取。用户已明确授权实际抓取动作测试；已执行一次左空爪张开10%及一次左臂上移1mm控制试验，完整抓取尚未执行。原Panda/X2仿真及正在运行的实机控制程序源文件保持不变，没有安装依赖。详细原始数据见 `reports/real_grasp_onboard_20261031_v1/`。

## 相机标定能否从 SDK 读取

能读取厂家提供的相机内参。厂家[传感器接口](https://x2-aimdk.agibot.com/zh-cn/v0.8.1/Interface/hal/sensor.html)明确列出：

| 数据 | 话题 | 类型 |
| --- | --- | --- |
| RGB 内参 | `/aima/hal/sensor/rgbd_head_front/rgb_camera_info` | `sensor_msgs/msg/CameraInfo` |
| 深度内参 | `/aima/hal/sensor/rgbd_head_front/depth_camera_info` | `sensor_msgs/msg/CameraInfo` |

保留各自原始分辨率、K、D、R、P、frame_id、binning、ROI 和时间戳，不再使用仿真60°视场假设。初期BatchMode认证未通过；本轮正常SSH认证后已实测读取。当前两路均1280×720，RGB焦距约694.18/694.77像素，深度焦距约619.88像素；厂家TF包含 `rgbd_head_front -> rgbd_depth_head_front` 变换。

在本目录的电脑 PowerShell 执行：

```powershell
.\read_camera_calibration.ps1
```

脚本由 SSH 正常交互认证，先检查 `x2-xlq-dev` 的 `dev.owner=xlq` 标签，再在已有 `xlq-arm-115` 环境运行订阅器。脚本通过标准输入发送，不写机载项目、不安装包、不启动或重启容器；容器未运行时会直接失败。输出保存到电脑新建报告文件，不保存认证信息。

也可在已有机器人容器终端直接查看：

```bash
ros2 topic echo --once /aima/hal/sensor/rgbd_head_front/rgb_camera_info
ros2 topic echo --once /aima/hal/sensor/rgbd_head_front/depth_camera_info
```

这些是相机出厂内参，不能替代相机到躯干、法兰到抓取中心的验证。探测器同时记录可用 TF 和 Orbbec Extrinsics 消息；驱动是否开启这些输出需要实际检查，不主动重启驱动。原始相机间外参平移单位可能是毫米，必须核对来源后转换为米。[Orbbec 官方坐标说明](https://orbbec.github.io/OrbbecSDK_ROS2/en/source/camera_devices/4_application_guide/coordinate_and_tf.html)与[官方标定例程](https://github.com/orbbec/pyorbbecsdk/blob/v2-main/examples/beginner/04_camera_calibration.py)说明了这些数据的用途与单位。

## 已接入的流程

1. `aimdk_bridge/grasp_rgbd_capture.py` 仅订阅原生 RGB、原始深度和两路 CameraInfo；按源时间戳选取相差不超过 40ms 的新鲜帧。分别保存 RGB、米制深度和元数据。原网页的伪彩深度预览与 RGB-only 保存功能保持不变。
2. `real_grasp.py prepare` 使用已有 YOLO 分割模型，或严格绑定同一 RGB-D 文件哈希的分割结果。用深度内参反投影，再用深度到 RGB 外参和 RGB 畸变模型投影到分割区域。检测框不能直接当成工件点云；相同图像大小也不表示深度已对齐 RGB。无效深度、重复实例、缺失掩模、稀疏观测均拒绝生成抓取输入。
3. `real_grasp.py reference` 用实测标准夹具姿态，将实际观测点云转换到标准工件系；不从 CAD 采样，不用当前待测配准结果反过来给自己标注。实机标准点云尚未采集，仿真模板不充作实测模板。
4. `real_grasp.py register` 直接调用原 v187 FPFH/RANSAC、多尺度 ICP、可见性评分 worker，与已验证的 X2 v6 共用同一相机 K 适配桥。保留 fitness≥0.5、RMSE≤1.5mm 的原门限；门限通过本身不保证实机位姿精度。初始姿态来自已知工作站先验，仍不是任意姿态无先验识别。
5. `aimdk_bridge/connector_grasp_adapter.py` 直接执行原 v171 点云分位数/后四分之一夹持点代码，沿用 X2 v6 垂直接近和六个绕夹持轴转角候选，使用当前编码器种子的 X2 IK 检查抓取和预抓取端点。
6. 抓取 TCP 转换为现有控制网页的法兰传感器原点，再转换为已有 `CartesianPanelControl.target_offsets` 接口的捕获坐标系增量。生成两臂依次张开、15mm预抓取、下降、闭合、5mm抬升、2秒观察的请求模板。当前只输出计划，不连接 SDK、不给面板发送请求、不自动接管或改变增益。

## 输入及命令

复制 `configs/real_grasp_calibration.example.json` 为自己的配置。未知变换为 null，不能把示例当作已完成标定。矩阵 `T_A_B` 把 B 系点变换到 A 系；相机为光学系（右、下、前），机器人统一 `torso_link`，单位米/rad。

需要确认：头部实时关节配置与外参对应；深度光学系到 RGB 光学系变换；深度光学系到躯干变换；现有面板控制原点到夹持中心的左右变换。若先用 URDF 名义外参，只能用于观测预览，保留 `camera_to_robot_measured=false`。不能把仿真 TCP145mm 数值直接视为实机标定。

采集程序在机器人本项目环境运行，内参话题按实际探测结果传入：

```bash
python -m x2_kinematics.aimdk_bridge.grasp_rgbd_capture --output captures/grasp_sample_001 --rgb-info-topic /aima/hal/sensor/rgbd_head_front/rgb_camera_info --depth-info-topic /aima/hal/sensor/rgbd_head_front/depth_camera_info
```

把该目录传回电脑后，在现有 YOLO Python 环境执行（下列大写参数代表自己的实际文件路径）：

```bash
python -m x2_kinematics.real_grasp prepare --capture CAPTURE_DIR --calibration CALIBRATION_JSON --model BEST_PT --output OBSERVATIONS_DIR
python -m x2_kinematics.real_grasp reference --observations STANDARD_OBSERVATIONS_DIR --fixture FIXTURE_JSON --output REAL_REFERENCE_DIR
python -m x2_kinematics.real_grasp register --observations OBSERVATIONS_DIR --reference REAL_REFERENCE_DIR --priors WORKSTATION_PRIORS_JSON --output REGISTRATION_DIR
python -m x2_kinematics.aimdk_bridge.connector_grasp_adapter --observations OBSERVATIONS_DIR --registration REGISTRATION_JSON --calibration CALIBRATION_JSON --panel-state PANEL_SNAPSHOT_JSON --output PLAN_DIR
```

夹具和工作站先验 JSON 均包含 `T_torso_body: {plug: 4x4, socket: 4x4}`；只有标准夹具文件需要 `fixture_pose_verified: true`。`PANEL_SNAPSHOT_JSON` 为同一时段面板 `/api/state` 输出。规划器核对本地 FK 与面板真实控制点，防止法兰/TCP或不同版本配置混用。

配准在电脑原 Open3D 环境的子进程执行，YOLO与动力学线程分离；未尝试将 Open3D 或训练栈安装到机载控制环境。脚本的 `--python` 可显式选择配准环境。

## 当前边界与验证

已完成独立部署和硬件接口小步测试，尚未完成真实抓取闭环。大范围接近需要带机器人/桌面碰撞约束的粗运动规划；这里不把仿真关闭碰撞的规划器直接搬到实机，也不自动放宽网页30mm/10°局部范围。当前门限内的所有目标都检查，超界直接报告，不截断、不自动重置参考。

原 v190 抓取验收依赖仿真双侧接触与真值离台高度，不能直接复制。请求模板要求实际夹爪反馈和新的视觉夹持/抬升证据，并增加相对转动检查；目前未实现在线视觉验收器或自动执行器。仅夹爪位置闭合、编码器运动或点云被遮挡，都不算实物抓取成功。关节估力沿用现有接口，本次没有加入已标定的接触力控制或声称力觉抓取成功。

现有v6夹内约10.4°转动问题仍未解决；因此没有把“插头跟着夹爪刚性运动”作为实机成功证据。本会话实际动作授权已获得，后续无需重复申请同一范围的动作授权；仍需补齐外参/TCP验证、实测标准模板、路径检查及控制跟随验证。

新几何/协议测试和原面板控制器接口测试覆盖：源时间戳配对、深度大小端与步长、K/ROI、非对齐RGB-D投影、缺失掩模/多实例拒绝、分割结果帧绑定、原抓取函数调用、TCP转换、捕获坐标系、超界拒绝。旧X2 v6保存点云通过新配准API回放，与原结果位置/姿态差均为0；这是同输入代码回归，不是实机实验。报告见 `reports/real_grasp_integration_20261031/`。

首次本地验证：新增16项测试通过，完整174项通过（11.392秒）；当时仅做本地帮助入口与PowerShell语法检查。后续机载读取和实际动作以下述实测记录为准。本轮新增测试后，完整182项本地测试通过（11.693秒）。

上述174项为首次本地接入记录，后续实测新增历史关节采样同步、可配置工件/手臂映射及有界硬件诊断测试。本轮RGB-D与关节历史配对成功：RGB-D相差0.210ms，头/腰/臂与深度相差约1.292/−2.710/1.292ms。移开夹爪遮挡后，YOLO默认640输入检出插头0.909、插座0.776，分别提取1422/2025个原生深度点。

当前相机画面左侧插头在躯干系Y<0、右侧插座在Y>0；当前工作站可配置 `role_to_arm={"plug":"right","socket":"left"}`，使用前仍需检查可达性和碰撞。抓取函数与控制目标适配已支持该映射，不固定沿用仿真的左右分配。

硬件结果：左空爪10%张开反馈通过；1mm上移试验实际位移约[0.054,−0.286,−0.038]mm，目标误差1.078mm，未确认跟随成功。试验参数为150N/m、12Ns/m，1mm静态位置误差只产生0.15N任务力，按当前姿态估算最大附加关节力矩约0.054Nm；刚度不足是合理候选原因，尚未通过改变Kp对照确认。运动阶段未报故障，试验后另观察到 `source_timestamp_stale_or_clock_mismatch` 锁存故障，测试端已退出控制，后续未增加运动。独立6秒只读探测未重现过期事件，不能由此宣布反馈故障已修复。
