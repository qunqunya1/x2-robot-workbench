"""Check an unverified tool candidate; numerical success is not hardware fit."""
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from x2_kinematics.__main__ import DEMO_Q
from x2_kinematics.benchmark_dual_wrench import run_case, plots
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.simulate import build_scene, initialise, penetrating_contacts, write
from x2_kinematics.simulate_wrench import StateOnlyDynamics

FOLDER = ROOT/"reports/omnipicker_candidate"
DIRECTORY = ROOT/"models/omnipicker_candidate"
URDF = DIRECTORY/"x2_ultra_omnipicker_candidate.urdf"
SIMPLE = DIRECTORY/"x2_ultra_simple_collision_omnipicker_candidate.urdf"


def normalized(node):
    if node is None:
        return None
    return node.tag, dict(node.attrib), tuple(normalized(c) for c in node)


def render_comparison(model, arms):
    old_dir = FOLDER/"original"
    old_dir.mkdir(exist_ok=True)
    old, old_arms, _ = build_scene(old_dir, urdf=ROOT/"models/x2_ultra_simple_collision.urdf")
    images = []
    font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 24)
    for m, a, title in ((old, old_arms, "Original vendor 1.3 terminal"),
                        (model, arms, "OmniPicker candidate - NOT hardware verified")):
        data, _, _ = initialise(m, a)
        renderer = mujoco.Renderer(m, height=720, width=960)
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [.1, 0, .03]
        camera.distance, camera.azimuth, camera.elevation = 1.6, 140, -10
        renderer.update_scene(data, camera=camera)
        img = Image.fromarray(renderer.render())
        renderer.close()
        draw = ImageDraw.Draw(img)
        draw.rectangle((0, 0, 960, 47), fill=(246, 249, 252))
        draw.text((15, 10), title, font=font, fill=(25, 45, 65))
        images.append(img)
    result = Image.new("RGB", (1920, 720))
    result.paste(images[0], (0, 0)); result.paste(images[1], (960, 0))
    result.save(FOLDER/"model_comparison.png")


def main():
    FOLDER.mkdir(parents=True, exist_ok=True)
    if (FOLDER/"validation.json").exists():
        raise FileExistsError("Preserve existing validation results")
    manifest = json.loads((DIRECTORY/"manifest.json").read_text(encoding="utf-8"))
    assert not manifest["real_robot_model_ready"]
    for name, digest in manifest["original_sha256"].items():
        assert hashlib.sha256((ROOT/"models"/name).read_bytes()).hexdigest() == digest
    original, replaced = ET.parse(ROOT/"models/x2_ultra.urdf").getroot(), ET.parse(URDF).getroot()
    for joint in original.findall("joint"):
        assert normalized(joint) == normalized(replaced.find(f"joint[@name='{joint.get('name')}']"))
    for link in original.findall("link"):
        if link.get("name") not in ("left_wrist_roll_link", "right_wrist_roll_link"):
            assert normalized(link.find("inertial")) == normalized(
                replaced.find(f"link[@name='{link.get('name')}']/inertial"))
    assert not any("wrist_roll_link.STL" in m.get("filename") for m in replaced.findall(".//mesh"))
    model, arms, metadata = build_scene(FOLDER, urdf=SIMPLE)
    data, qi, vi = initialise(model, arms)
    initial_contacts = penetrating_contacts(model, data)
    write(FOLDER/"initial_contacts.json", initial_contacts)
    render_comparison(model, arms)
    candidate = PinocchioDynamics(URDF, rotor_inertia=.005, viscous_damping=.03)
    baseline = PinocchioDynamics(ROOT/"models/x2_ultra.urdf")
    reference = StateOnlyDynamics(model, qi, vi)
    rng = np.random.default_rng(2026102961)
    maxima = dict(gravity_Nm=0., mass_matrix_kg_m2=0., nonlinear_Nm=0., unchanged_wrist_fk=0.)
    for _ in range(32):
        q = candidate.lower+rng.uniform(.25, .75, 14)*(candidate.upper-candidate.lower)
        dq = rng.uniform(-.1, .1, 14)
        m, b = candidate.terms(q, dq)
        mr, br = reference.terms(q, dq)
        maxima["gravity_Nm"] = max(maxima["gravity_Nm"], float(np.max(np.abs(candidate.gravity(q)-reference.gravity(q)))))
        maxima["mass_matrix_kg_m2"] = max(maxima["mass_matrix_kg_m2"], float(np.max(np.abs(m-mr))))
        maxima["nonlinear_Nm"] = max(maxima["nonlinear_Nm"], float(np.max(np.abs(b-br))))
        for side in ("left", "right"):
            maxima["unchanged_wrist_fk"] = max(maxima["unchanged_wrist_fk"], float(np.max(np.abs(candidate.pose(q, side)-baseline.pose(q, side)))))
    q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
    results = []
    if not initial_contacts:
        cfg = dict(posture="nominal", output_frame="sensor", load_frame="sensor",
                   duration=6., feedback_hz=1000, window_s=.005,
                   wrist_from_sensor=manifest["wrist_from_tool_mount"],
                   sensor_convention="environment_on_robot", dynamics_urdf=str(URDF))
        for i, mode in enumerate(("no_load", "moving")):
            case = dict(cfg, name="omnipicker_"+mode, mode=mode)
            results.append(run_case(model, arms, case, FOLDER, 2026102962+i))
        plots(FOLDER, results, plot_cases=(("omnipicker_moving", "omnipicker_local_wrench.png"),),
              coordinate_label="CANDIDATE only: OmniPicker mount-local axes, fixed zero-angle fingers")
    numeric_pass = (maxima["gravity_Nm"] < .001 and maxima["mass_matrix_kg_m2"] < 1e-5 and
                    maxima["nonlinear_Nm"] < .001 and maxima["unchanged_wrist_fk"] < 1e-12)
    report = dict(numerical_success=numeric_pass and not initial_contacts and all(r["success"] for r in results),
                  dynamics_consistency_pass=numeric_pass, collision_check_pass=not initial_contacts,
                  motion_tests_ran=bool(results),
                  real_robot_model_ready=False, status="UNVERIFIED_CANDIDATE", random_configurations=32,
                  maximum_absolute_differences=maxima, initial_contacts=initial_contacts, model=metadata,
                  gripper_only_mass_kg=manifest["gripper_only_mass_kg"],
                  gravity_change_at_demo_Nm=(candidate.gravity(q)-baseline.gravity(q)).tolist(),
                  physics_results=results, assumptions=manifest["compatibility_assumptions"],
                  required_before_real_use=manifest["required_before_real_use"], robot_commands_sent=False)
    write(FOLDER/"validation.json", report)
    lines = ["# 原版 X2 Ultra + OmniPicker 候选模型核验", "",
             "**状态：候选模型，原版裸腕/转接件参数未验证，不能认定为实机模型。**", "",
             f"候选模型验收通过：{report['numerical_success']}；动力学一致性通过：{numeric_pass}；"
             f"碰撞检查通过：{not initial_contacts}；随机构型数：32。", "",
             "原版 1.3 全部原关节变换/限位保留，除最后腕部外的连杆惯量未改动。原始文件校验和保持一致。",
             "末端腕部和安装变换暂借用官方 1.4 夹爪版本；这是跨型号适配假设，不是厂家对原版的适配证明。",
             "先移除原手形末端的几何和惯量，再替换为裸腕候选及双 OmniPicker，避免双计载荷。",
             "夹爪所有关节固定在厂商零角快照，尚未实现开合/自适应机构和开度变化下的动力学。",
             "官方 URDF 逐连杆相加的单夹爪质量为 0.41689308 kg；产品手册约 0.43 kg，两者并非完全相同。", "",
             "![原模型与候选模型](model_comparison.png)", "",
             "## Pinocchio 与 MuJoCo 最大差值", "",
             *[f"- {k}: {v:.8g}" for k, v in maxima.items()], "",
             f"初始碰撞记录数：{len(initial_contacts)}。动态测试"
             +(f"通过：{sum(r['success'] for r in results)}/{len(results)}。" if results else "因初始碰撞未运行。"), "",
             "腕部碰撞几何交叠不能直接证明实物机械不兼容；需要原版裸腕/转接件数据区分粗略碰撞几何与适配问题。", "",
             "## 实机前尚需核对", "", *["- "+s for s in manifest["required_before_real_use"]], "",
             "默认重力补偿/估计器的URDF未自动切换；之前报告仍对应原始模型。详见工程 OMNIPICKER_MODEL.md。", ""]
    (FOLDER/"测试报告.md").write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=True), flush=True)
    return 0 if report["numerical_success"] else 2


if __name__ == "__main__":
    sys.exit(main())
