# 胯部 IMU 倾斜重力补偿

网页后端已支持吊挂、接近静止时的倾斜重力方向。原来的固定竖直假设不再用于此模式：读取胯部 IMU 姿态，把世界重力转换到模型根坐标，再交给 Pinocchio 计算双臂重力矩。腰部角度仍来自实际反馈。

## 计算和坐标

```text
g_imu   = R_world_imu.T @ [0, 0, -9.81]
g_model = R_model_imu @ g_imu
tau_g   = Pinocchio.computeGeneralizedGravity(model, q_actual)
```

向量单位 m/s²，四元数从 ROS 的 x/y/z/w 字段读取，内部使用 w/x/y/z。`R_model_imu` 默认由当前 URDF 的 `imu_in_pelvis_link` 固定安装关系计算，本模型为单位旋转。可在配置中通过 `panel_imu_to_base_rotation` 提供经过标定的安装旋转。当前使用厂家 URDF 的标称外参，不表示已经完成实物外参标定。

订阅 `/aima/hal/imu/torso/state`：厂家将此话题定义为**胯部 IMU**；`/aima/hal/imu/chest/state` 才是胸部。两者的 `frame_id` 都固定为 `base_link`，不能据此把胸部数据直接当胯部数据。[厂家传感器接口](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/hal/sensor.html)

重力计算使用姿态四元数；加速度仅用于静止程度和方向一致性检查，不直接把动态加速度当重力。本地网页配置现为 `panel_base_motion_guard_enabled=false`：角速度、加速度和方向差只作诊断，不拦截控制，也不再要求连续静止 1 秒；倾角范围按姿态四元数判断，仍为≤45°。IMU 超过 100 ms 未更新、无效姿态或姿态超过配置范围仍会触发故障。设为 `true` 可恢复原来的运动门槛与 1 秒预热。运动中的估力只作诊断；本次改动尚未部署。笛卡尔故障回退保留重力和阻尼，不保证位置保持。

该方法适用于有支撑、接近静止的底座。未建立浮动基座加速度动力学，不能把它当作行走/大幅摆动时的完整动力学补偿。45°是本阶段配置范围，不是硬件极限。

## 机载配置与启动

网页后端优先读取 `configs/aimdk_panel_live.json`（存在时），否则读取原 `aimdk_1_1_5.json`。独立网页配置记录本次吊挂条件、用户确认的原生 MC 已关闭，以及 SDK 力矩字段语义证据。网页控制权按用户已关闭 MC 的约定管理；该网页入口不再使用 boot_id 作为接管门槛。原来的 `aimdk_1_1_5.json` 未被这次实机配置覆盖。

控制字段语义依据实际生成消息和厂家文档：`JointState.effort` 单位为 N·m。这是字段/单位核验，不是力矩精度、摩擦或六维力偏置标定。[厂家关节接口](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/joint_control.html)

正常入口仍为 `open_robot_panel.ps1`；若机载后端已经运行，使用 `open_robot_panel.ps1 -AttachOnly` 建立电脑转发。网页的“启动条件检查”显示倾角、角速度、IMU 稳定状态及具体越限关节。接管前不创建硬件指令发布器；本次验证没有点击实机启动按钮。

## 验证

本地完整 88 项测试通过，机载接入与 IMU 测试合计 38 项通过。新增检查覆盖四元数逆旋转、侧倾/俯仰/yaw、非单位安装旋转、与独立降维 Pinocchio 模型对照、数据过期/晃动拒绝，以及故障保持目标不漂移。

无外载的数值案例中：把正确倾斜重力提供给模型后，虚拟六维力的重力残差回到数值零；错误沿用竖直重力则产生非零估力。这只验证算法链路，没有证明真实力精度。实机记录见 `reports/joint_web_panel/`，法兰坐标与训练传感器标定仍待完成。
