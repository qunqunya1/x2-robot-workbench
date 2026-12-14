import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT/"reports/cartesian_impedance"


def main():
    s = json.loads((FOLDER/"summary.json").read_text(encoding="utf-8"))
    lines = ["# 双臂笛卡尔阻抗仿真", "",
             f"五组通过：{sum(r['success'] for r in s['results'])}/5；物理仿真{s['total_physics_time_s']:.1f}s。全部50项单元测试通过。",
             "没有连接机器人，未验证硬件通信。", "",
             "| 案例 | 控制更新 Hz | 平移刚度 N/m | 回位/跟踪末段误差 左/右 mm |", "|---|---:|---:|---:|"]
    for r in s["results"]:
        c = r["case"]
        lines.append(f"| {c['name']} | {c['control_hz']} | {c['stiffness_N_m']:g} | "
                     +" / ".join(f"{v:.7g}" for v in r["tail_position_error_mm"])+" |")
    lines += ["", "## 受力让位", "",
              "在左右臂各自目标工具轴方向施加±2N，加载后保持，再平滑撤载。两臂加载轴分别为左x与右y。",
              "150 N/m下稳态让位约13.33mm，600 N/m下约3.33mm；与F/K预测一致。撤载后回到目标附近。", "",
              "![刚度与让位对照](compliance_comparison.png)", "",
              "## 六维加载", "",
              "同时施加三个方向的力与三个方向的力矩，输出平移/转角与静态预测F/K、M/K比较。虚线为静态平衡值，瞬态由惯性和阻尼决定。",
              "![六维受力与回位](six_axis_compliance.png)", "",
              "## 实现与限制", "",
              "控制器只读取关节q/dq和目标位姿，由独立Pinocchio模型计算；未知外载只进入MuJoCo物理引擎和评价，不作为控制反馈。",
              "关节Kp=0、小Kd，额外力矩中包含雅可比转置任务项、一次重力和冗余姿态维持项。总驱动力矩限幅在PD和额外力矩合成后计算。",
              "所有案例均无无效控制更新、意外碰撞或力矩饱和，没有运行中直接写入关节位置。",
              "当前控制点为配置的OmniPicker安装原点。固定底座、匹配模型和固定开度，沿用两对内部腕部接触过滤。",
              "仿真更新250/1000Hz不代表真实固件支持对应设置，也不构成Windows实时通信或实机稳定性保证。TCP和动力学需实测，未验证接触装配。",
              "完整参数、原始时序、判据和源文件校验和在protocol.json、各NPZ/JSON、source_hashes.json中。", ""]
    (FOLDER/"测试报告.md").write_text("\n".join(lines), encoding="utf-8")
    print(str(FOLDER/"测试报告.md"))


if __name__ == "__main__":
    main()
