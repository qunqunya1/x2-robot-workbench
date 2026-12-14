# 单次识别、双臂自动抓取入口

入口：`tools/run_dual_grasp_once.py`。它依次执行一次初始 RGB-D 采集、YOLO、标准观测点云配准、双侧抓取目标选择，然后自动执行右/左侧对应的插座和插头抓取。角色由观测结果决定，执行顺序为插座、插头。

每侧依次进行关节路径接近、笛卡尔预抓取精调、打开夹爪、下降、闭合、抬升 5 mm。阶段之间不需要人工再次启动。只有最初进行目标识别，之后复用缓存；第二臂规划使用第一臂运动后的实际关节状态。腰部坐标变化通过编码器 FK 更新，不能补偿未知的骨盆平移、支架整体运动或工件被移动。

默认只计算初始目标，不运动。增加 `--execute` 才执行实机动作。网页后端和本地 8765 转发需已运行，且控制器就绪、没有其他控制者。SSH 登录使用终端交互或用户已有密钥，代码不保存密码。所有机载写入仅在 `x2-xlq-dev` 专属目录。

在项目目录 PowerShell 执行：

```powershell
$env:PATH="C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env/Library/bin;C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env;"+$env:PATH
& 'C:/Users/xlqyyds/.codex/runtimes/x2_pinocchio/env/python.exe' -B tools/run_dual_grasp_once.py --output reports/dual_grasp_new_run --execute --estimated-force-diagnostic-only
```

`--capture <目录>` 使用指定的初始 RGB-D，仅识别一次。`--cache-root <既有运行目录>` 显式复用已经识别、配准过的初始场景，不再识别；只有工件和支撑条件保持不变时才适用。输出目录必须是新目录，避免覆盖记录。

任一阶段失败立即停止；不自动复位故障、不自动重试。创建输出目录下的 `ABORT` 文件，可终止正在执行的阶段。运行结果写入 `result.json`，每侧、每个阶段单独留存轨迹和错误。

两侧动作执行完成与实际抓住工件分别记录。闭合和抬升完成后，`object_grasp_success` 仍为空，需实物确认；当前原型没有通过“夹爪闭合”等同于抓取成功。手眼变换和 145 mm TCP 尚未实测标定，碰撞模型采用厂家闭指几何，未实测开指包络和夹持工件几何。

目前已验证自动阶段衔接、失败阻止后续动作、既有故障阻止采集/运动。完整双臂实机抓取尚未成功验证，不能将上述测试当作实机成功记录。
