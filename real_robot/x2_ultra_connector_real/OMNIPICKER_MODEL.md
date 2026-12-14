# 原版 X2 Ultra 的 OmniPicker 末端替换

用户已确认：X2 Ultra（不带 -N），原厂 OmniPicker、转接件和手指。

当前状态：用户确认 Ultra 与 Ultra-N 使用相同原厂夹爪并授权采用该组件；本地模型已完成替换并启用。原版手臂关节定义保持，末端采用官方 OmniPicker 组件参数。FK/IK、Pinocchio 重力补偿/外力估计和 MuJoCo 仿真通过统一配置选取新模型。尚未进行实机惯量辨识、TCP标定或硬件控制。

默认选择文件为 configs/active_robot_model.json。新模型位于 models/x2_ultra_omnipicker，完整与碰撞版分别为 x2_ultra_omnipicker.urdf、x2_ultra_omnipicker_simple_collision.urdf。原始厂商模型与历史候选保留。

## 为什么必须替换

现有 1.3 URDF 的左右 wrist_roll_link 同时包含手形外观、碰撞几何和整块末端惯量，没有独立可直接拆卸的手部子树。原末端质量分别为 0.30304 kg、0.303847 kg。仅换显示网格，或保留原惯量再附加夹爪，都会使动力学模型与实物不一致。

更换要同时处理末端几何、碰撞、裸腕和夹爪的质量/质心/惯量、安装变换、抓取 TCP，以及虚拟六维传感器的参考点和轴向。腕部关节本身必须保留。

你已有的重力补偿程序未改动。之后应核对其是否已经包含夹爪/转接件载荷，避免重复补偿。

## 官方来源及型号差异

厂家仓库说明：X2 Ultra 使用 X2_URDF-v1.3.0；X2 Ultra -N 使用 X2_URDF-v1.4.0。公开的完整 OmniPicker 变体在 1.4 目录中。本工程以用户对共同原厂夹爪的确认作为选用依据，保留1.3手臂并采用其夹爪组件；这不等于厂家发布了该合成模型或完成实测惯量辨识。

- 官方仓库与型号说明：https://github.com/AgibotTech/agibot_x2_urdf
- 已下载的固定提交：575cc6b988f976c23550e0db85aa1e5475d3652d
- 夹爪版本源文件：https://github.com/AgibotTech/agibot_x2_urdf/blob/575cc6b988f976c23550e0db85aa1e5475d3652d/X2_URDF-v1.4.0/X2-Ultra_omnipicker.urdf
- 厂商产品手册：https://www.agibot.com.cn/DOCS/PM/X1

资源在 models/vendor_agibot_x2 中，保留许可证、提交号、下载清单和网格校验和。模型没有作为程序代码执行。

## 保留的历史候选

- models/omnipicker_candidate/x2_ultra_omnipicker_candidate.urdf
- models/omnipicker_candidate/x2_ultra_simple_collision_omnipicker_candidate.urdf
- models/omnipicker_candidate/manifest.json
- configs/virtual_flange_sensor_omnipicker_candidate.json

候选保留全部原版关节定义/限位，以及除最后腕部之外的惯量，替换原手形末端几何和惯量后引入官方夹爪子树。单夹爪连杆质量相加为 0.41689308 kg；该值来自 URDF，与产品手册约 0.43 kg 不完全相同。候选裸腕的 0.107 kg 及其惯量/网格取自 1.4，未证明适用于原版。

当前启用版采用同一组双臂安装变换和组件惯量；夹爪所有关节固定在厂家零角快照，不暗示真实闭合状态或行程百分比。该快照用于固定开度下的运动/力估计，不能验证夹爪开合、自适应机构或开度变化下的力估计。

另明确记录两项候选修改：右腕源碰撞引用了手形网格，候选改为与裸腕 visual 一致的延长件；夹爪底座原本缺少 collision，候选以其 visual 网格补充。没有删除检测到的碰撞或添加碰撞排除项。

工具安装原点与抓取 TCP 分开；本轮未标定实际抓取 TCP。虚拟传感器配置 calibration_confirmed=False，manifest 中 real_robot_model_ready=False。

## 历史候选检查记录

原版手臂各关节变换/限位保持不变，腕部 FK 差为零。32 个随机构型下，Pinocchio 与 MuJoCo 最大重力矩差约 1.33e-6 N·m，质量矩阵差约 6.75e-8 kg·m²。

碰撞检查发现左右 wrist_yaw_link 与候选 wrist_roll_link 的碰撞几何交叠，最大约 31.6 mm。该结果可能涉及简化碰撞几何或跨型号末端适配，不能直接证明实物安装不兼容。候选验收未通过，动态力估计测试未启动，失败记录完整保留。

报告：reports/omnipicker_candidate/测试报告.md。

新增四项模型结构测试通过，全部 41 项单元测试通过。单元测试通过不抵消碰撞失败或跨型号参数未验证。

## 本轮启用及验证

工程替换已按用户选择完成，不再以重新确认夹爪型号为前置条件。当前配置已将软件默认模型切换到双OmniPicker，并将虚拟传感器安装变换写入 configs/virtual_flange_sensor.json；先前配置有备份。

原先腕部交叠按同一机械腕组件的内部接触处理，显式过滤每臂 wrist_yaw_link 与 wrist_roll_link，共两对。网格与惯量没有为通过检测而缩小；没有全局关闭碰撞。其他连杆、夹爪、环境及跨臂碰撞保持启用；两侧腕部表面加入已知障碍物均成功检测。内部两对接触仍不在验证范围，URDF导入其他引擎时需加载同目录SRDF。

详细凸分解试验因计算成本停止，未用于启用模型；工具 tools/build_omnipicker.py 仅输出独立实验目录。

32个构型动力学交叉核对、三姿态重力补偿开关对照、四组双臂外力估计和24/24方向检查通过。全部44项单元测试通过。运动加载时无噪声力RMSE左0.01837 N / 右0.01632 N；加入假设反馈噪声后为左0.06821 N / 右0.06816 N。

最新报告：reports/omnipicker_selected_v2/测试报告.md。重新运行可用 ./run_local.ps1 -Mode omnipicker，新结果写入独立时间戳目录，不覆盖历史记录。

实机阶段仍需标定抓取TCP、检查真实工具/工件惯量、摩擦与反馈接口；这些是后续精度验证，不影响已完成的本地模型选择。你已有的实机重力补偿程序未改动。

由于候选动力学已经加入夹爪惯量，匹配模型会从残差中扣除其重力/惯性；这仍需与训练传感器原始读数、去零或载荷补偿状态对齐。之前的九组/六组力估计报告使用原始模型，不代表 OmniPicker 实机精度。
