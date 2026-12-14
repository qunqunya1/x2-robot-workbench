# xlq 机载开发容器：部署记录

完成时间：2026-10-29，约 20:20（Asia/Shanghai）。

## 2026-12-10 Pico 走路与双臂切换

- 在自有容器的 `/workspace/container` 安装新版 `x2-workbench-teleop.py`、`teleop_features.py` 和 `teleop_balance.py`。机载备份及验证日志位于 `/workspace/logs/pico-walk-switch-sYk2huEd/`。
- 机载 57 项模拟测试、安装后导入和 SHA-256 核对通过。8765 面板在线且实例未更换，命令计数前后均为零。容器没有重启，本次仅同步与验证文件，未启动 Pico 或 PC Service。

## 2026-12-03 工作台遥操部署

- 有线登录 `agi@10.0.1.41`，核验 `x2-xlq-dev` 容器归属及工作区挂载。专属 HOME 已有 XRoboToolkit PC Service Headless 1.0.0.0（ARM64）。通过 `/workspace/container/x2-teleop-pc-service.sh` 试跑，验证本进程绑定 60061 和 63901，再结束试跑。工作台按遥操会话启动 PC Service。
- 新版遥操入口为 `/workspace/container/x2-workbench-teleop.py`，同目录依赖 `teleop_features.py`。现役 `dashboard_gravity_pose` 加载同一 `flock` 互锁，机载 8765 只读回读显示反馈在线、发布组为空、双臂/腰腿/夹爪指令计数为零。
- 机载采集目录和分区余量可经工作台 SSH 查询，两段三相机合成记录可批量导出。备份、文件哈希和验收记录在 `/workspace/logs/teleop-deploy-20261203-yi97qC3K/`。Pico 配对和实机运动待现场验证。

## 2026-12-03 工作台运行绑核

- 实机工作台面板固定在 CPU 0、1，桌面通过 `teleop_ssh.sh` 启动的遥操与 XR 回零使用 CPU 4、5，PC Service 使用 CPU 6、7。开发命令和现有采集数据操作沿用原来的绑核。
- 已将 [PC Service 启动脚本](x2-teleop-pc-service.sh) 部署到自有环境 `/workspace/container/x2-teleop-pc-service.sh`。机载旧脚本备份位于 `/home/agi/xlq-dev/logs/pc-affinity-v9ta3cb7/`。工作台每次启动遥操时读取本机脚本，无需重建桌面程序。

## 当前状态

已在 `agi@192.168.31.149` 建立并启动用户自己的容器，使用 Podman 管理：

- 容器：`x2-xlq-dev`，ID `485ad058d84b`，标签 `dev.owner=xlq`。
- 镜像：`localhost/x2-xlq-dev:20261029`，ID `c97f16394d38`。
- 专属目录：`/home/agi/xlq-dev`；容器内 `/workspace`。
- 专属 SDK：宿主机 `/home/agi/xlq-dev/sdk`，容器内 `/workspace/sdk`。
- 容器独立 HOME：`/home/dev`，映射到专属根目录下的 `home/`。

## 实测环境与验证

| 检查 | 结果 |
| --- | --- |
| 平台 | Ubuntu 22.04.5 / aarch64 / Jetson |
| 登录页软件版本 | `release-lx2501_3_t2d5-soc1-v1.1.5`，这是登录页 Agi version 原文 |
| 宿主机 L4T | R36，revision 4.3 |
| 容器基础镜像 | NVIDIA `l4t-base:r36.2.0`，按厂家配方挂载本机运行时 |
| SDK 来源 | 机上厂家 SDK `/home/agi/aimdk` 的独立复制；没有修改原件 |
| SDK 自带版本文件 | `aimdk v0.0.0-g14fe2e8` |
| SDK 编译 | 5 个包全部成功；退出码 0，总耗时约 9 分 12 秒 |
| 编译包 | `aimdk_msgs`、`ruckig`、`examples`、`py_examples`、`robotop` |
| 编译提示 | examples / ruckig 有编译器 note / warning；没有失败包 |
| Python | 3.10.12 |
| ROS Python | `rclpy`、`aimdk_msgs` 导入通过 |
| Python 依赖 | NumPy 1.21.5、OpenCV Python 4.5.4、Ruckig 0.15.3 导入通过 |
| SDK Python 示例包 | `robotop`、`py_examples` 导入通过 |
| CUDA | `cuInit(0)` 返回 0；可见 1 个 GPU |
| ROS 发现 | 8 秒检查中发现 89 个 `/aima/` 话题 |
| 自动环境 | 交互 shell 自动加载 ROS / SDK / 专属 DDS 配置，通过验证 |
| 隔离检查 | private IPC；可写 bind 来源仅专属目录、专属 HOME 和 `/dev` |
| 内存限制 | 6 GiB |
| CPU 方式 | 当前 rootless cgroup 仅支持 memory/pids；脚本使用 taskset 的 CPU 0、1，交互 shell 实测 `nproc=2` |

运行记录保存在机载 `/home/agi/xlq-dev/logs/`：`sdk-build.log`、`sdk-build.exit`、`verification.json`、`verification.stderr`、`deployment-state.json`、`interactive-entry-check.log`、`python-packages.txt` 等。最终验证退出码为 0，stderr 为空。本地 `reports/` 保存验证结果及部署状态副本。

## ROS 配置处理

最初按厂家共享 IPC 配置检查时，发现 Fast DDS 共享内存锁断言。没有删除或修复宿主机共享内存文件，也没有改其他环境；改为本容器专属的 UDPv4 配置 `dds-xlq.xml`，使用机器人内部地址 `10.0.1.41`，并在自己的容器上启用 private IPC。新容器已重新验证 ROS 发现与 CUDA。

日志消费者写入自己的 `/workspace/logs/fastdds.log`，避免终端被 DDS 日志刷屏。高带宽图像订阅和端到端控制时延尚未测试；后续根据实际应用单独验证。

## 使用

在电脑终端连接：

```bash
ssh agi@192.168.31.149
```

连接后进入自己的容器：

```bash
~/xlq-dev/container/enter.sh
```

项目代码放在容器 `/workspace/projects`。SDK 的后续修改与编译仅针对 `/workspace/sdk`。详细操作见同目录 `README.md`。

## 范围

仅建立和验证开发环境，没有运行运动示例，没有部署装配策略，没有升级固件，没有在宿主机安装软件包。初次部署时使用系统 Python 3.10；后续追加的 Miniconda 见下文。尚未安装 PyTorch。后续按项目实际需要，仅在本容器中补充依赖。

其他人的容器未被修改、停止或重启。最终列表中，原有容器 ID 与首次检查一致，持续运行约 40 分钟。公共不可变基础镜像层和构建缓存被正常复用；本项目拥有独立的镜像标签、容器写层、SDK 副本、HOME 和开发目录。

资源边界已写入项目根目录 `AGENTS.md`，用于后续开发时继续遵守用户要求。

## 2026-10-29 追加 Miniconda

用户授权在自己的容器中安装 Miniconda。已从 Anaconda 官方仓库下载并校验 `Miniconda3-py310_26.9.4-0-Linux-aarch64.sh`，SHA256 为 `fcbe104a99e0dcaee79748bf691b24bf6793daed397ac8eb49c064d57a394c1c`。

- Miniconda / Conda：26.9.4；base Python：3.10.22；平台：linux-aarch64。
- 容器内安装目录：`/home/dev/miniconda3`，在 xlq 专属持久化 HOME 下。
- shell 初始化只修改 `/home/dev/.bashrc`，配置写入 `/home/dev/.condarc`；默认不自动激活 base，系统 Python 保持 `/usr/bin/python3`。
- 重建原始容器时，保留相同 HOME 挂载及路径即可继续使用；仅导出原始镜像不会包含该持久目录里的 Miniconda。
- 原容器没有被重启或重建，镜像标签没有覆盖，其他人的资源没有修改。
- 安装记录在 `logs/miniconda-install.log`、`miniconda-install-source.txt`、`miniconda-info.json`；使用检查在 `miniconda-verification.log`。
- 可复现安装脚本：本目录 `install-miniconda.sh`。
- 使用检查退出码为 0：新交互 shell 可运行 `conda --version`；默认 `/usr/bin/python3` 导入 `rclpy`、`aimdk_msgs` 成功；`conda activate base` 切换到 `/home/dev/miniconda3/bin/python`，`conda deactivate` 后恢复系统 Python；`auto_activate: False`。

官方安装包索引及校验和：[Anaconda Miniconda 仓库](https://repo.anaconda.com/miniconda/)。

## 2026-10-30 追加 1.1.5 双臂重力 / 力估计接入

核验 `x2-xlq-dev` 的 `dev.owner=xlq` 标签后启动自己的容器，沿用 `/workspace/sdk` 的独立 SDK 副本。机器人登录版本为 `release-lx2501_3_t2d5-soc1-v1.1.5`，SDK 自报 `aimdk v0.0.0-g14fe2e8`。已读取实际 Python / C++ 示例和消息定义，没有运行运动示例。

- 仅在自己的持久 HOME 中新增 Conda 环境 `xlq-arm-115`：Python 3.10.22、Pinocchio 4.1.0、NumPy 2.2.6、SciPy 1.15.2。真实 ROS / SDK 导入及消息序列化通过。
- 新项目 `/workspace/projects/x2_arm_runtime_115`，宿主对应 `/home/agi/xlq-dev/projects/x2_arm_runtime_115`。采用全新目录，没有覆盖已有项目。
- 机载 13 项接入测试通过；本地完整 63 项通过。最终只读 10 秒接收 1359 条手臂反馈、计算 297 个窗口；标准力消息发布 0 条，自己的硬件命令发布器列表为空，电机指令为零。
- 有 236 次采样时间连续性拒绝并重新预热，尚未验证持续 250 Hz 实时闭环。左臂当时可观测性不足，标定和训练输入对齐仍待完成。
- 用户确认当前零力矩状态可略越模型规划限位，只读估力将其标为提示，补偿输出仍保留限位检查。
- 没有改变机器人控制模式、停止原生 MC、修改固件、操作其他人的环境或下发重力补偿。

只读入口：进入容器后运行 `cd /workspace/projects/x2_arm_runtime_115 && bash run_observe.sh --duration-s 10`。日志及环境记录在 `/workspace/logs/arm-runtime-115`，使用说明为项目内 `AIMDK_1_1_5_DEPLOYMENT.md`。认证信息没有写入工程或日志。

## 2026-10-30 有线接入与 IMU 倾斜重力补偿

用户确认二开板有线地址为 `10.0.1.41`，机器人吊挂、原生 MC 已关闭。仅使用自己的 `x2-xlq-dev` 容器。网页接管检查已增加本次开机控制权确认、胯部 IMU 静止/新鲜度检查和在线重力方向更新。

- 原始配置未覆盖；独立机载配置为 `/workspace/projects/x2_arm_runtime_115/configs/aimdk_panel_live.json`，控制权绑定当前 boot_id，重启后旧确认失效。
- 使用 `/aima/hal/imu/torso/state` 的胯部姿态及 URDF 标称安装旋转更新 Pinocchio 重力向量。默认支持 45°以内、接近静止的倾斜，未建立底座加速度模型。
- 本地 88 项、机载接入与 IMU 38 项测试通过。实机只读约 11.2°倾斜被接受，重力向量约 `[1.902,0.017,-9.624]` m/s²。硬件命令发布器未创建，电机指令为零。
- 当前左肩侧摆约 -7.1°，低于模型下界 -3.5°；网页继续显示此启动条件，不自动扩大限位。
- 实机网页 `http://127.0.0.1:8765` 通过电脑 SSH 转发访问。后端已在自己的容器中运行；已有后端时使用 `open_robot_panel.ps1 -AttachOnly`。
- 验证副本在本地 `程序/x2_ultra_connector_real/reports/joint_web_panel/imu_onboard`，说明为 `IMU_GRAVITY.md`。尚未执行真实补偿/运动，法兰与力觉精度标定仍待完成。
