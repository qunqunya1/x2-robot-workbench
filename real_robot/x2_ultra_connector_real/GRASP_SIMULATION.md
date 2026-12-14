# X2 单头部相机：插头、插座双抓取

**范围纠正：本文件以下5/5是另外搭建的功能原型，不是Panda当前方法迁移。** 原型入口已改为`-Mode connector-grasp-prototype`。当前`-Mode connector-grasp`运行实际Panda方法适配，见[PANDA_METHOD_TRANSFER.md](PANDA_METHOD_TRANSFER.md)。

2026-10-29完成开发试抓1例、独立预声明随机摆放5例及不闭爪反向检查1例。正式5例双抓取均通过，不闭爪对照两件均未离台。现有50项单元测试仍全部通过。本轮没有连接实机、运行SAC或插装。

报告与视频：

- [验证报告](reports/connector_grasp_validation_v2/presentation/X2单相机双臂抓取验证报告.md)
- [双臂抓取完整视频](reports/connector_grasp_validation_v2/presentation/X2单相机双臂抓取_完整过程.mp4)
- [实际单相机输入点云](reports/connector_grasp_validation_v2/presentation/单头部相机输入点云.png)
- [逐例数据与保护源文件校验](reports/connector_grasp_validation_v2/presentation/验证审计.json)

## 重跑

在本目录运行：

```powershell
.\run_local.ps1 -Mode connector-grasp-prototype
```

使用已有独立Pinocchio环境，运行一个默认种子的完整抓取试验；结果进入新的时间戳目录，不覆盖现有结果。可用`-OutputDirectory reports/your_new_run`指定新的目录。无需安装依赖，无硬件通信。

多种子与不闭爪对照的完整命令保存在各次`protocol.json`字段及模块帮助中：`x2_kinematics.connector_grasp_v2 --output 新目录 --seeds 4202001 4202002 4202003 4202004 4202005`；加`--no-close`执行反向对照。应在现有Pinocchio运行环境中运行。

## 设置及范围

桌面离地76cm，工件位于躯干前方约36cm、左右相隔26cm；35mm预抓接近、25mm抬升。固定底座、腰腿和头关节。使用原DT06-6S/DT04-6P外观，自由物体与外包围盒夹持碰撞；两侧各60mm柔性线缆、名义固定端间距50mm。没有工件—夹爪焊接或运行中改写关节位置。

头部RGB-D安装变换来自URDF，分辨率1920×1080。URDF未提供相机内参，60°垂直视场为暂定仿真值。RGB颜色/工作区提取前景，深度反投影；标准点云由同一相机在已知标准摆放下观测取得。局部ICP利用水平桌面约束，只估计XY和偏航。没有使用CAD采样点、当前物体真值或仿真分割ID生成动作。抓后可见点仅做覆盖记录，没有证明六维在线配准。

新场景恢复OmniPicker原关节轴/范围与反向耦合，使用仿真位置伺服；未标定真实自适应机构。抓取TCP暂按安装原点沿夹爪Z方向145mm定义。数值可达性来源与完整目标保存在`reports/connector_grasp_development_v1/reachability.json`，场景直接读取这一保留文件；修改布局后须重新检查预抓、抓取和抬升可达性。

按用户授权，机器人自碰撞及机器人/夹爪对桌面的碰撞临时关闭；原生夹指对工件、工件对桌面、线缆对桌面保持物理接触。过滤清单见每次`model/scene_receipt.json`，因此5/5仅为该诊断配置下的功能结果，不是无碰撞迁移或完整装配成功率。

接近/下降使用关节PD与Pinocchio重力补偿；抬升/保持复用笛卡尔阻抗。估力复用`VirtualFlangeSensorEstimator`，仅输入时间戳、关节角/速度和实际模拟驱动力矩。接触真值只用于评价，不参与估计。无噪声模型一致仿真的小误差不代表实机精度。

**接SAC时注意符号：X2估力已是环境对机器人，不能再次沿用旧Panda原始传感器的取负。** 当前只是估力记录接入，未运行或声称完成SAC迁移。下一步先恢复必要的自碰撞/桌面检测，再补抓后六维感知与策略输入适配。

原默认URDF、活动模型配置、动力学与估力模块均未改；开发v1与正式v2源码及数据分别保留。原有实机控制、重力补偿及共享机器人环境未动。
