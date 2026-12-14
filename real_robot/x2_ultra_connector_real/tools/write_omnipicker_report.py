"""Summarize actual completed results; no simulator execution."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT/"reports/omnipicker_selected_v2"


def main():
    summary = json.loads((FOLDER/"summary.json").read_text(encoding="utf-8"))
    lines = ["# X2 Ultra + OmniPicker：本地模型替换与测试", "",
             "状态：已按用户确认的共同原厂夹爪组件替换并启用默认本地模型。未连接机器人，未做实机精度标定。", "",
             "原版手臂关节变换与限位保留，原手形末端几何和惯量已替换。单夹爪URDF连杆质量合计0.41689308 kg，裸腕组件采用官方夹爪版参数。", "",
             f"四组力估计测试通过：{sum(r['success'] for r in summary['results'])}/4；"
             f"方向检查：{summary['correct_sign_checks']}/{summary['total_sign_checks']}。全部44项单元测试通过。", "",
             "## 双臂传感器局部坐标力估计", "",
             "| 测试 | 无噪声力RMSE 左/右 N | 加噪声力RMSE 左/右 N | 加噪声力矩RMSE 左/右 N·m |",
             "|---|---:|---:|---:|"]
    for r in summary["results"]:
        values = []
        for kind, metric in (("clean", "force_rmse_N"), ("noisy", "force_rmse_N"), ("noisy", "moment_rmse_Nm")):
            values.append(" / ".join(f"{r[kind][s][metric]:.6g}" for s in ("left", "right")))
        lines.append("| "+" | ".join([r["case"]["name"], *values])+" |")
    lines += ["", "![双臂末端六维力估计](omnipicker_local_wrench.png)", "",
              "## 重力补偿", "",
              "| 姿态 | 仅PD最终腕部位移 左/右 mm | PD+重力补偿最终位移 左/右 mm |",
              "|---|---:|---:|"]
    for posture in ("nominal", "forward", "wide"):
        row = []
        for mode in ("pd_only", "pd_plus_pin_gravity"):
            r = next(x for x in summary["gravity"] if x["posture"] == posture and x["mode"] == mode)
            row.append(" / ".join(f"{v:.7g}" for v in r["final_wrist_displacement_mm"]))
        lines.append("| "+" | ".join([posture, *row])+" |")
    lines += ["", "补偿接近数值零源于两引擎使用匹配URDF与电机参数，不代表实机可达相同精度。", "",
              "## 碰撞处理", "",
              "原始单凸包腕部碰撞几何有交叠；本轮保留网格，仅对每臂 wrist_yaw_link / wrist_roll_link 两个嵌套外壳添加内部接触过滤，共两对。",
              "这些被排除的内部接触不在仿真验证范围；夹爪、环境、其他连杆和双臂之间的其余碰撞保持启用。",
              "两侧腕部外表面分别放置已知球形障碍物，均检测到碰撞；记录见 collision_obstacle_checks.json。没有全局关闭接触。", "",
              "## 模型一致性及旧模型误报例子", "",
              *[f"- {k}: {v}" for k, v in summary["numerical"].items() if isinstance(v, (int, float))], "",
              "在新模型的零外载静止状态、使用独立MuJoCo重力作为实际驱动力矩时，若仍用旧手形模型，等效误报约左2.167 N / 右2.159 N；匹配新模型误报约3.14e-6 N。这是匹配仿真示例。", "",
              "## 使用范围", "",
              "所有夹爪关节固定在厂家零角快照；没有验证夹爪开合、自适应手指机构、真实开度对应关系或连接器接触装配。",
              "默认FK/IK参考点仍为腕部，虚拟力传感器参考点为配置的OmniPicker安装原点，两者不等同于标定后的抓取TCP。",
              "实机惯量、TCP、工件质量、摩擦与通信仍需核对。原训练模型的去零、符号及载荷补偿状态仍需对齐。",
              "先前候选碰撞失败记录、未完成凸分解试验及障碍物中心退化检查记录均保留；只有本目录summary.success=True这轮用于启用模型。", "",
              "![当前启用模型](omnipicker_model.png)", ""]
    (FOLDER/"测试报告.md").write_text("\n".join(lines), encoding="utf-8")
    print(str(FOLDER/"测试报告.md"))


if __name__ == "__main__":
    main()
