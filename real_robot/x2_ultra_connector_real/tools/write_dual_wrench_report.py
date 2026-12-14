"""Make a compact report from the actual saved streaming benchmark."""
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT/"reports/dual_wrench_streaming"


if __name__ == "__main__":
    summary = json.loads((FOLDER/"summary.json").read_text(encoding="utf-8"))
    names = {"left_only": "仅左臂加载", "right_only": "仅右臂加载", "both_independent": "双臂不同轴加载",
             "forward_both": "前伸姿态", "wide_both": "外展姿态", "moving_both": "双臂运动加载",
             "moving_no_load": "双臂运动无外载", "offset_tcp_moving": "人工偏移TCP", "feedback500_moving": "500Hz反馈"}
    lines = ["# 双臂六维外力估计：持续反馈接口与扩展仿真", "", "日期：2026-10-29。未连接机器人。", "",
             f"结果：{'九组全部通过' if summary['success'] else '存在未通过案例'}；物理仿真共 {summary['total_simulation_time_s']:.1f} s；"
             f"静态方向检查 {summary['correct_static_sign_checks']}/{summary['total_static_sign_checks']} 正确。", "",
             "## 逐臂误差", "",
             "| 案例 | 无噪声力 RMSE 左/右 N | 无噪声力矩 RMSE 左/右 N·m | 加噪力 RMSE 左/右 N | 加噪力矩 RMSE 左/右 N·m |",
             "| --- | --- | --- | --- | --- |"]
    for row in summary["results"]:
        clean, noisy = row["clean"], row["noisy"]
        pair = lambda data, key: " / ".join(f"{data[side][key]:.6g}" for side in ("left", "right"))
        lines.append(f"| {names[row['case']['name']]} | {pair(clean, 'force_rmse_N')} | {pair(clean, 'moment_rmse_Nm')} | {pair(noisy, 'force_rmse_N')} | {pair(noisy, 'moment_rmse_Nm')} |")
    lines += ["", "静态数据使用预定脉冲平台段，运动数据使用开始 0.1 s 后的全部估计；全程误差和峰值另外保存在各案例 JSON。噪声不是实测噪声：q 标准差 0.0001 rad、dq 0.001 rad/s、每个力矩样本 0.01 N·m。", "",
              "## 未加载臂误报检查", "",
              "| 单侧加载案例 | 未加载臂 | 无噪声误报力峰值 N | 无噪声误报力矩峰值 N·m |", "| --- | --- | ---: | ---: |"]
    for row in summary["results"]:
        cross = row["crosstalk"]
        if cross:
            lines.append(f"| {names[row['case']['name']]} | {cross['unloaded_arm']} | {cross['peak_spurious_force_N']:.6g} | {cross['peak_spurious_moment_Nm']:.6g} |")
    lines += ["", "这个结果只表明固定刚性底座和匹配模型下未发现算法串扰或左右索引错误，不保证真实躯干/腰部运动时无耦合。", "",
              f"![双臂加载曲线]({(FOLDER/'dual_six_axis_tracking.png').as_posix()})", "",
              f"![双臂运动曲线]({(FOLDER/'dual_moving_tracking.png').as_posix()})", "",
              "## 已实现的可调用接口", "",
              "`DualArmWrenchEstimator.update(JointFeedback(...))` 持续接收时间戳、双臂 q/dq 和总实际驱动力矩，输出左右各六个分量、有效标志、原因及窗口时间。不接受外力真值或仿真加速度。", "",
              "1 kHz 输入配 5 ms 窗口时输出 200 Hz；500 Hz 输入配 10 ms 窗口时输出 100 Hz。输出带有过去窗口和 10 Hz 低通的延迟。缺测、时间倒退、NaN、力矩来源改变会清除状态并要求重新预热。", "",
              "七项新接口测试全部通过。单臂饱和只使该臂结果无效；重建 PD 力矩明确标记 reconstructed，不描述成独立测量。", "",
              "## 原始记录", "",
              "- protocol.json：预定案例、阈值、噪声和控制假设。",
              "- summary.json 与 *_result.json：逐臂六分量误差、峰值、方向检查和有效样本数。",
              "- *.npz：带时间戳的关节数据、估计结果、仅用于评价的外载和窗口信息。",
              "- source_hashes.json：本轮代码指纹。", "",
              "工程目录运行 `./run_local.ps1 -Mode dual-wrench` 可在新目录重跑，调用说明见 `DUAL_ARM_WRENCH.md`。", "",
              "## 结论边界", "",
              "本轮通过的是九个开发案例中的估计实现和数值判据，不是实机力传感精度或连接器装配质量。底座/腰腿固定，真实 OmniPicker 质量、工件载荷、摩擦迟滞和通信尚未标定；偏移 TCP 是人工参考点，不代表真实夹爪模型。"]
    target = FOLDER/"测试报告.md"
    target.write_text("\n".join(lines)+"\n", encoding="utf-8")
    print(target)
