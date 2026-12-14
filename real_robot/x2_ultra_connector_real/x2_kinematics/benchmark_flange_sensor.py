"""Independent physics tests of moving local virtual flange sensor outputs."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation

from .benchmark_dual_wrench import run_case, plots
from .simulate import ROOT, build_scene, write


def synthetic_mounts():
    mounts = {}
    for side, xyz, angles in (("left", [.025, -.015, .04], [25, -15, 35]),
                              ("right", [-.02, .01, .035], [-20, 10, -55])):
        t = np.eye(4)
        t[:3, 3] = xyz
        t[:3, :3] = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
        mounts[side] = t.tolist()
    return mounts


def cases():
    base = dict(posture="nominal", output_frame="sensor", load_frame="sensor", duration=6.,
                mode="moving", feedback_hz=1000, window_s=.005,
                wrist_from_sensor=synthetic_mounts(), sensor_convention="environment_on_robot")
    return [dict(base, name="sensor_local_pulses", mode="both", duration=12.6),
            dict(base, name="sensor_local_moving"),
            dict(base, name="sensor_torso_load_moving", load_frame="torso"),
            dict(base, name="sensor_support_delta", sensor_convention="support_delta"),
            dict(base, name="sensor_tcp_shift", tcp_offset_m=[.01, -.02, .09]),
            dict(base, name="sensor_feedback500", feedback_hz=500, window_s=.010)]


def report(folder, summary):
    lines = ["# 法兰传感器局部坐标输出：仿真测试报告", "",
             "双臂各自输出 [Fx,Fy,Fz,Mx,My,Mz]；以配置的传感器原点为参考，轴向随各臂末端旋转。", "",
             f"六组测试通过情况：{sum(r['success'] for r in summary['results'])}/6。"
             f"方向检查：{summary['correct_static_sign_checks']}/{summary['total_static_sign_checks']}。", "",
             "测试安装变换为人为设置：左右传感器各有不同的三轴安装旋转与非零平移。不是实际 OmniPicker 的标定。", "",
             "| 案例 | 无噪声力RMSE 左/右 N | 加噪声力RMSE 左/右 N | 加噪声力矩RMSE 左/右 N·m |",
             "|---|---:|---:|---:|"]
    for r in summary["results"]:
        pairs = []
        for kind, metric in (("clean", "force_rmse_N"), ("noisy", "force_rmse_N"), ("noisy", "moment_rmse_Nm")):
            pairs.append(" / ".join(f"{r[kind][s][metric]:.6g}" for s in ("left", "right")))
        lines.append("| "+" | ".join([r["case"]["name"], *pairs])+" |")
    lines += ["", "![双臂局部传感器坐标六维估计](sensor_local_moving.png)", "",
              "## 核验范围", "",
              "局部轴向六轴正负载荷、末端运动、躯干方向载荷到局部轴的投影、支撑反力符号、估计点已有TCP偏移、500Hz反馈。",
              "Pinocchio估计器只接收时间戳与关节q/dq/总力矩；施加载荷和用于评价的变换由MuJoCo状态独立计算。", "",
              "本轮共用刚性固定底座、相同URDF和匹配电机参数，未模拟真实夹爪/工件质量或实机通信。噪声是假设的独立高斯反馈噪声。",
              "传感器输出是动力学模型残差对应的等效外载；未建模的工具重力/惯性可能混入。未自动复现原训练传感器的去零、载荷补偿或归一化。",
              "support_delta仅改变残差载荷符号，不能自动保证与原训练模型观测等价。详情见工程FLANGE_SENSOR.md。", ""]
    (folder/"测试报告.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"reports/flange_sensor_local")
    folder = parser.parse_args().output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    if (folder/"protocol.json").exists():
        raise FileExistsError("Existing trials are preserved; choose a fresh output directory")
    declared = cases()
    model, arms, metadata = build_scene(folder)
    protocol = dict(cases=declared, model=metadata, frame="moving sensor axes at configured sensor origin",
                    pinocchio_version=pin.__version__, mujoco_version=mujoco.__version__,
                    thresholds=dict(clean_force_rmse_N=.15, clean_moment_rmse_Nm=.015),
                    synthetic_mounts_not_hardware_calibration=True,
                    sensor_noise_std=dict(q_rad=.0001, dq_rad_s=.001, torque_Nm=.01),
                    control="50Hz joint targets/Pinocchio gravity, 1kHz impedance loop",
                    evaluation="pulse plateaus .40-.65s; moving outputs after .1s; all-time errors separately saved",
                    quantity="equivalent external load; support_delta is sign-only, no tool baseline synthesis",
                    torque_truth_boundary="estimator inputs are timestamp, q, dq, actual total torque only",
                    robot_commands_sent=False)
    write(folder/"protocol.json", protocol)
    results = [run_case(model, arms, c, folder, 2026102950+i) for i, c in enumerate(declared)]
    summary = dict(success=all(r["success"] for r in results), results=results,
                   total_simulation_time_s=sum(c["duration"] for c in declared),
                   correct_static_sign_checks=sum(x["correct"] for r in results for x in r["static_sign_checks"]),
                   total_static_sign_checks=sum(len(r["static_sign_checks"]) for r in results),
                   robot_commands_sent=False)
    write(folder/"summary.json", summary)
    plots(folder, results, plot_cases=(("sensor_local_pulses", "sensor_local_pulses.png"),
                                      ("sensor_local_moving", "sensor_local_moving.png"),
                                      ("sensor_torso_load_moving", "sensor_torso_load_moving.png")),
          coordinate_label="moving SENSOR-LOCAL axes, configured sensor origin")
    report(folder, summary)
    sources = ["x2_kinematics/"+name for name in ("flange_sensor.py", "dual_wrench.py", "pinocchio_backend.py",
                                                "wrench.py", "benchmark_dual_wrench.py", "benchmark_flange_sensor.py")]
    write(folder/"source_hashes.json", {p: hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in sources})
    print("SUMMARY", json.dumps(dict(success=summary["success"], output=str(folder)), ensure_ascii=True), flush=True)
    return 0 if summary["success"] else 2


if __name__ == "__main__":
    sys.exit(main())
