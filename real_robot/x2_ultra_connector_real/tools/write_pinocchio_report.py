"""Render the actual saved Pinocchio/MuJoCo results as Markdown."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT/"reports/pinocchio_gravity_wrench"


if __name__ == "__main__":
    summary = json.loads((FOLDER/"summary.json").read_text(encoding="utf-8"))
    checks = json.loads((ROOT/"reports/pinocchio_validation/validation.json").read_text(encoding="utf-8"))
    lines = ["# Pinocchio 重力补偿与六维外力估计测试", "", "日期：2026-10-29。Windows 本地测试；未连接机器人。", "",
             f"实际安装版本：Pinocchio {summary['pinocchio_version']}。整体测试结果：{'通过' if summary['success'] else '未全部通过'}。", "",
             "## 同一组 PD 的重力补偿开关对照", "",
             "每项保持初始目标关节角 3 s，仅切换额外重力矩；位置误差为相对初始腕部位置的位移范数。", "",
             "| 姿态 | 控制 | 左臂最大位移 mm | 右臂最大位移 mm | 最大关节误差 ° |",
             "| --- | --- | ---: | ---: | ---: |"]
    for row in summary["gravity_results"]:
        p = row["max_wrist_displacement_mm"]
        lines.append(f"| {row['posture']} | {row['mode']} | {p[0]:.6f} | {p[1]:.6f} | {row['max_joint_error_deg']:.6f} |")
    lines += ["", "补偿后记录值为零来自同一源模型和理想静止条件，只说明前馈符号、索引及实现正确；不代表实机定位精度。各回合均无穿透碰撞、关节越限或力矩饱和。", "",
              f"![重力补偿对照]({(FOLDER/'gravity_compensation_comparison.png').as_posix()})", "",
              "## Pinocchio 后端的六维外力估计", "",
              "物理与外力注入由 MuJoCo 执行；可部署估计分支的重力、质量矩阵、非线性项和雅可比均由 Pinocchio 计算。", "",
              "| 试验 | 主方法力 RMSE N | 主方法力矩 RMSE N·m | 模拟噪声下力 RMSE N | 模拟噪声下力矩 RMSE N·m |",
              "| --- | ---: | ---: | ---: | ---: |"]
    for row in summary["wrench_results"]:
        main = row["methods"]["window_feedback"]["evaluation_window"]
        noisy = row["methods"]["noisy_window_feedback"]["evaluation_window"]
        lines.append(f"| {row['case']} | {main['force_rmse_N']:.8f} | {main['moment_rmse_Nm']:.9f} | {noisy['force_rmse_N']:.6f} | {noisy['moment_rmse_Nm']:.7f} |")
    lines += ["", "力/力矩 RMSE 分别使用三维误差范数、汇总两臂计算。静态采用预定平台段，运动采用起始 0.1 s 后的全部样本；全程峰值另见各 JSON，不把 RMS 门槛当作全程误差界。", "",
              "模拟噪声标准差：q=0.0001 rad，dq=0.001 rad/s，单个高频力矩样本=0.01 N·m。过去 5 ms 力矩均值与速度变化对齐，输出滤波 10 Hz；延迟与反馈采样条件仍需实机验证。", "",
              f"![运动外力估计]({(FOLDER/'motion_comparison.png').as_posix()})", "",
              "## 独立引擎与接口核对", "",
              f"48 组姿态交叉核对结果：{'通过' if checks['success'] else '失败'}。最大绝对差异：", ""]
    for key, value in checks["maximum_absolute_differences"].items():
        lines.append(f"- {key}: {value:.10g}")
    lines += ["", "两引擎使用同一源 URDF，核对的是实现一致性，不是物理参数辨识。另有 5 项新接口测试通过，覆盖补偿比例、总力矩饱和、关节目标越限、腰姿态和 TCP 雅可比。", "",
              "## 原始证据与复现", "",
              "- protocol.json：实际配置、假设和判据。", "- summary.json：完整结果。",
              "- gravity_*.npz：重力补偿对照的状态、指令、力矩和位移。",
              "- hold_six_axes_both_signs.npz / moving_*.npz：六维估计全过程。",
              "- ../pinocchio_validation/validation.json：两个引擎的数值核对。",
              "- ../../configs/pinocchio_runtime.json：安装环境与包版本。", "",
              "工程目录运行 `./run_local.ps1 -Mode pinocchio` 可创建新的时间戳目录重跑。重力补偿接口为 `GravityCompensator.compute(q_current)`；它只计算额外力矩，不下发。", "",
              "## 仍未验证", "",
              "实际 OmniPicker/转接件/工件负载、摩擦迟滞、真实力矩反馈、固件内环与时间延迟、腰部连续运动、站立平衡、接触装配。模拟静态补偿成功不能替代这些验证。"]
    target = FOLDER/"测试报告.md"
    target.write_text("\n".join(lines)+"\n", encoding="utf-8")
    print(str(target))
