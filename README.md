# X2 实机工作台

Windows C# / WebView2 桌面应用及自有 X2 Ultra 机载环境的控制、诊断和部署源码。

- [桌面应用说明](real_robot/desktop_app/README.md)涵盖构建、实机面板、遥操、回放和数据采集。
- [X2 运动学与控制](real_robot/x2_ultra_connector_real/README.md)包含关节控制、笛卡尔阻抗、重力补偿和六维力估算。
- [机载部署说明](部署/x2_xlq_dev/README.md)介绍自有机载容器和 SDK 的布置。

在 Windows PowerShell 中构建桌面应用。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\real_robot\desktop_app\build.ps1
```

实机连接使用自己的机载环境。YOLO 权重、实机采集及标定数据、SSH 凭据、构建产物和论文工程需另行准备。关节摩擦标定需要桌面端与机载 Dashboard 同时支持 `reciprocal_friction_v1`。

厂商机器人模型随各自目录中的许可和来源说明一并保留。
