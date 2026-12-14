# X2 Ultra：xlq 独立机载开发环境

该目录保存 xlq 专属容器的构建配方和使用脚本。部署状态与验证结果见 `DEPLOYMENT.md`；本文件本身不代表已完成部署。

2026-10-30 新增双臂动力学接入：项目位于 `/workspace/projects/x2_arm_runtime_115`，独立环境为 `xlq-arm-115`。进入容器后可执行 `cd /workspace/projects/x2_arm_runtime_115 && bash run_observe.sh --duration-s 10` 做只读观察。详细说明见本地 `程序/x2_ultra_connector_real/AIMDK_1_1_5_DEPLOYMENT.md`，机载项目中也有同名文档。当前未执行电机指令或装配策略。

## 专属资源

| 资源 | 名称或位置 |
| --- | --- |
| 机器人 SSH（有线二开板） | `agi@10.0.1.41` |
| 容器 | `x2-xlq-dev` |
| 镜像 | `localhost/x2-xlq-dev:20261029` |
| 机载专属根目录 | `/home/agi/xlq-dev` |
| 构建与启动文件 | `/home/agi/xlq-dev/container` |
| 独立 SDK 副本 | `/home/agi/xlq-dev/sdk`，容器内 `/workspace/sdk` |
| 项目代码 | `/home/agi/xlq-dev/projects`，容器内 `/workspace/projects` |
| 日志 | `/home/agi/xlq-dev/logs` |
| 容器 HOME | `/home/dev`，对应专属目录下的 `home/` |

密码不写入这些文件。

## 进入环境

从自己电脑连接机器人：

```bash
ssh agi@10.0.1.41
```

在机器人 SSH 终端执行：

```bash
~/xlq-dev/container/enter.sh
```

此命令仅启动或复用 `x2-xlq-dev`，并检查 `dev.owner=xlq` 标签，不会删除或重建已有容器。交互终端自动加载 ROS 和本 SDK 的构建结果。

仅退出终端：

```bash
exit
```

停止自己的容器（在机器人 SSH 终端执行）：

```bash
podman stop x2-xlq-dev
```

## 日常开发

在容器中将代码放到 `/workspace/projects`，依赖安装在这个容器或自己的 Conda 环境中。先记录依赖和版本，再写入专属 Dockerfile 或依赖清单，以便以后重建。使用 `python -m pip` 时先确认当前激活的环境。

## Miniconda

已在本容器的专属 HOME 安装 Miniconda 26.9.4（ARM64，base Python 3.10.22），路径 `/home/dev/miniconda3`，对应宿主机专属目录 `/home/agi/xlq-dev/home/miniconda3`。安装包和配置随这个持久化 HOME 保存；原始镜像没有被替换，其他容器与宿主机全局 Python 没有修改。

重新进入容器即可使用：

```bash
conda --version
conda env list
```

Conda 不自动激活 base，默认 `python3` 仍是 ROS 使用的 `/usr/bin/python3`。需要时显式激活环境，完成后退出：

```bash
conda activate base
conda deactivate
```

实际项目依赖建议放在单独创建的环境中。Conda 的 Python 与系统 Python 分别管理依赖；Python 同为 3.10 不代表所有 ROS / NumPy 二进制依赖可直接混用。此次没有额外创建项目环境或安装 PyTorch。

安装操作保存为 `container/install-miniconda.sh`（本地为本目录同名文件），固定官方 ARM64 安装包与 SHA256。在相同容器目录结构中重建环境时，可在容器内执行：

```bash
bash /workspace/container/install-miniconda.sh
```

该脚本仅写入专属 HOME 和日志目录，不覆盖已有的未知安装。

## SDK 编译与检查

重建自己的 SDK（容器内）：

```bash
cd /workspace/sdk
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

只读环境、CUDA 和 ROS 发现检查（容器内；不发布运动命令）：

```bash
source /workspace/container/env.sh
python3 /workspace/container/verify.py
```

## 重建镜像

在机器人 SSH 终端执行：

```bash
cd ~/xlq-dev/container
taskset -c 0,1 nice -n 10 podman build --network=host --jobs=2 -t localhost/x2-xlq-dev:20261029 .
```

重建镜像不会自动替换已有容器。部署新镜像前先保留当前依赖清单和需要的数据，另行规划只针对本容器的更新。

## 隔离边界

- 不修改、停止、重启或删除其他人的容器，不覆盖其他人的镜像标签。
- 不挂载其他人的开发目录，不在 `/home/agi/aimdk` 原件中编译。SDK 初始副本从固件提供的 `/home/agi/aimdk` 读取；后续所有改动和编译均在专属副本中完成。
- 固件管理的 ROS、CUDA 和共享库通过只读挂载使用；容器文件系统和可写开发目录独立。DDS 使用专属 `dds-xlq.xml`，固定 ROS Domain 0 和机器人内部接口 `10.0.1.41`；通过 UDP 通信，不使用 Fast DDS 共享内存传输，IPC 命名空间也单独建立。若 SDK 程序另外创建 ROS 节点，需先加载 `env.sh`。
- ROS 通信、GPU 和物理设备仍属于同一机器人，共享网络。因此目录隔离不能防止开发程序发出影响机器人的控制命令。此次验证只检查环境和发现话题；没有验证高带宽相机传输或运动控制。
- 该机器的 rootless cgroup 只委派 memory/pids，不能设置 CPU 硬配额。构建、启动和进入脚本通过 `taskset -c 0,1` 使用两个 CPU，SDK 编译并行度为 2，容器内存上限为 6 GiB。直接绕过这些脚本进入的进程不受此 CPU 亲和设置保证。GPU 没有单独配额。
- 固件升级后重新核验 ROS/CUDA 运行环境及 SDK 匹配；不要自动用网上最新 SDK 覆盖当前副本。

## 官方依据

- [AimDK 容器开发方案](https://x2-aimdk.agibot.com/zh-cn/latest/quick_start/container_dev.html)：Dockerfile 来源；修改了编译并行度、专属标识和环境入口，启动脚本使用独立工作区且不删除旧容器。
- [开发计算单元](https://x2-aimdk.agibot.com/zh-cn/latest/about_agibot_X2/onboard_computer.html)：Orin NX / ARM64。

本部署不安装机器人宿主机的软件包、不修改固件、不调整系统用户映射、不设置开机运动程序。
