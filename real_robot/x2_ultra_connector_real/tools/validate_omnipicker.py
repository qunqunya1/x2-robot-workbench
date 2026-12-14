"""Validate the selected OmniPicker assembly; preserve all earlier failures."""
import argparse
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
from x2_kinematics.simulate_pinocchio import gravity_trial, POSTURES, GRAVITY_MODES
from x2_kinematics.simulate_wrench import StateOnlyDynamics
from x2_kinematics.wrench import estimate_wrench

DIRECTORY = ROOT/"models/x2_ultra_omnipicker"
URDF = DIRECTORY/"x2_ultra_omnipicker.urdf"
SIMPLE = DIRECTORY/"x2_ultra_omnipicker_simple_collision.urdf"


def render(model, arms, folder):
    data, _, _ = initialise(model, arms)
    renderer = mujoco.Renderer(model, height=720, width=960)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [.12, 0, .04]
    cam.distance, cam.azimuth, cam.elevation = 1.85, 140, -10
    renderer.update_scene(data, camera=cam)
    image = Image.fromarray(renderer.render())
    font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 23)
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 960, 48), fill=(246, 249, 252))
    draw.text((15, 12), "X2 Ultra + OmniPicker | selected local model", font=font, fill=(25, 45, 65))
    image.save(folder/"omnipicker_model.png")
    renderer.close()


def obstacle_check(model, arms, folder):
    data, _, _ = initialise(model, arms)
    checks = []
    root_source = ET.parse(SIMPLE).getroot()
    assets = {(SIMPLE.parent/m.get("filename")).resolve().name: (SIMPLE.parent/m.get("filename")).resolve().read_bytes()
              for m in root_source.findall(".//mesh")}
    for side in ("left", "right"):
        geom = next(i for i in range(model.ngeom) if model.body(model.geom_bodyid[i]).name == side+"_wrist_roll_link"
                    and (model.geom_contype[i] or model.geom_conaffinity[i]))
        mesh = model.geom_dataid[geom]
        vertices = model.mesh_vert[model.mesh_vertadr[mesh]:model.mesh_vertadr[mesh]+model.mesh_vertnum[mesh]]
        # Place the sphere on an actual outer mesh vertex, rather than at a
        # potentially hollow/symmetric mesh origin (degenerate containment).
        local_point = vertices[np.argmax(vertices[:, 0])]
        point = data.geom_xpos[geom]+data.geom_xmat[geom].reshape(3, 3) @ local_point
        root = ET.parse(folder/"scene.xml").getroot()
        ET.SubElement(root.find("worldbody"), "geom", name="known_test_obstacle", type="sphere", size=".006",
                      pos=" ".join(format(v, ".17g") for v in point))
        test = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
        test_data, _, _ = initialise(test, arms)
        contacts = [c for c in penetrating_contacts(test, test_data)
                    if "known_test_obstacle" in (c["geom1"], c["geom2"])]
        checks.append(dict(arm=side, obstacle_detected=bool(contacts), contacts=contacts))
    write(folder/"collision_obstacle_checks.json", checks)
    return checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"reports/omnipicker_selected_v2")
    folder = parser.parse_args().output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    if (folder/"protocol.json").exists():
        raise FileExistsError("Existing results preserved: use --output with a fresh directory")
    manifest = json.loads((DIRECTORY/"manifest.json").read_text(encoding="utf-8"))
    base = dict(posture="nominal", duration=6., output_frame="sensor", load_frame="sensor",
                feedback_hz=1000, window_s=.005, wrist_from_sensor=manifest["wrist_from_tool_mount"],
                sensor_convention="environment_on_robot", dynamics_urdf=str(URDF))
    cases = [dict(base, name="omnipicker_no_load", mode="no_load"),
             dict(base, name="omnipicker_local_pulses", mode="both", duration=12.6),
             dict(base, name="omnipicker_moving", mode="moving"),
             dict(base, name="omnipicker_feedback500", mode="moving", feedback_hz=500, window_s=.010)]
    model, arms, metadata = build_scene(folder, urdf=SIMPLE)
    protocol = dict(cases=cases, model=metadata, compatibility_basis=manifest["compatibility_basis"],
                    collision_method=manifest["collision_method"], robot_commands_sent=False,
                    thresholds=dict(force_rmse_N=.15, moment_rmse_Nm=.015),
                    noise_std=dict(q_rad=.0001, dq_rad_s=.001, torque_Nm=.01),
                    fixed_gripper_pose="all vendor finger angles zero; no gripper movement",
                    limitations=["matched URDF/motor parameters", "fixed base/waist/legs",
                                 "no real inertia or TCP identification", "no workpiece mass"],
                    gravity_test="same PD, feedforward off/on; three postures, 3s each")
    write(folder/"protocol.json", protocol)
    data, qi, vi = initialise(model, arms)
    contacts = penetrating_contacts(model, data)
    write(folder/"initial_contacts.json", contacts)
    render(model, arms, folder)
    if contacts:
        print("INITIAL_COLLISION", json.dumps(contacts), flush=True)
        return 2
    assert model.nexclude == 2
    obstacles = obstacle_check(model, arms, folder)
    assert all(c["obstacle_detected"] for c in obstacles)
    reference = StateOnlyDynamics(model, qi, vi)
    backend = PinocchioDynamics(URDF, rotor_inertia=.005, viscous_damping=.03)
    old = PinocchioDynamics(ROOT/"models/x2_ultra.urdf")
    rng = np.random.default_rng(2026102967)
    max_g = max_mass = max_bias = max_fk = 0.
    for _ in range(32):
        q = backend.lower+rng.uniform(.25, .75, 14)*(backend.upper-backend.lower)
        dq = rng.uniform(-.1, .1, 14)
        mass, bias = backend.terms(q, dq); mref, bref = reference.terms(q, dq)
        max_g = max(max_g, float(np.max(np.abs(backend.gravity(q)-reference.gravity(q)))))
        max_mass = max(max_mass, float(np.max(np.abs(mass-mref))))
        max_bias = max(max_bias, float(np.max(np.abs(bias-bref))))
        for side in ("left", "right"):
            max_fk = max(max_fk, float(np.max(np.abs(backend.pose(q, side)-old.pose(q, side)))))
    q = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
    # Zero real external load; drive torque supplied by the independent
    # plant's gravity. Diagnose the bias from keeping the old hand model.
    residuals = {"matched": backend.gravity(q)-reference.gravity(q),
                 "old_hand": old.gravity(q)-reference.gravity(q)}
    bias_demo = {}
    for label, residual in residuals.items():
        bias_demo[label] = {}
        for i, side in enumerate(("left", "right")):
            est = estimate_wrench(backend.jacobian(q, side), residual[i*7:(i+1)*7])
            bias_demo[label][side] = dict(force_N=float(np.linalg.norm(est.wrench[:3])),
                                         moment_Nm=float(np.linalg.norm(est.wrench[3:])))
    numeric = dict(random_configurations=32, gravity_max_error_Nm=max_g, mass_max_error_kg_m2=max_mass,
                   bias_max_error_Nm=max_bias, original_wrist_fk_max_error=max_fk,
                   zero_load_old_model_bias_demo=bias_demo)
    write(folder/"dynamics_crosscheck.json", numeric)
    gravity = []
    for posture, q_start in POSTURES.items():
        for mode in GRAVITY_MODES:
            result = gravity_trial(model, arms, posture, q_start, mode, folder, dynamics=backend)
            gravity.append(result)
            print("GRAVITY", posture, mode, result["physics_valid"], result.get("final_wrist_displacement_mm"), flush=True)
    results = [run_case(model, arms, c, folder, 2026102968+i) for i, c in enumerate(cases)]
    plots(folder, results, plot_cases=(("omnipicker_local_pulses", "omnipicker_local_pulses.png"),
                                      ("omnipicker_moving", "omnipicker_local_wrench.png")),
          coordinate_label="OmniPicker mount-local axes; joint telemetry only")
    success = (max_g < .001 and max_mass < 1e-5 and max_bias < .001 and max_fk < 1e-12 and
               all(r["physics_valid"] for r in gravity) and
               all(r["holding_target_passed"] for r in gravity if r["mode"] == "pd_plus_pin_gravity") and
               all(r["success"] for r in results))
    summary = dict(success=bool(success), application_model="X2 Ultra + OmniPicker",
                   hardware_validated=False, initial_contacts=contacts, exclusions_added=2,
                   obstacle_checks_passed=all(c["obstacle_detected"] for c in obstacles),
                   numerical=numeric, gravity=gravity, results=results,
                   correct_sign_checks=sum(x["correct"] for r in results for x in r["static_sign_checks"]),
                   total_sign_checks=sum(len(r["static_sign_checks"]) for r in results),
                   robot_commands_sent=False, limitations=protocol["limitations"])
    write(folder/"summary.json", summary)
    sources = [ROOT/"tools/select_omnipicker_model.py", Path(__file__), URDF, SIMPLE,
               DIRECTORY/"collision_policy.json",
               ROOT/"x2_kinematics/dual_wrench.py", ROOT/"x2_kinematics/flange_sensor.py",
               ROOT/"x2_kinematics/pinocchio_backend.py", ROOT/"x2_kinematics/benchmark_dual_wrench.py"]
    write(folder/"source_hashes.json", {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    print("SUMMARY", json.dumps(dict(success=success, output=str(folder))), flush=True)
    return 0 if success else 2


if __name__ == "__main__":
    sys.exit(main())
