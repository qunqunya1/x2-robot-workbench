"""Fixed-base MuJoCo Cartesian tracking test with real physics integration.

The local vendor simplified collision URDF is used without deleting its
collision shapes. Waist/head/leg joints are welded for this arm-only test.
No robot SDK, network access, or hardware commands.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET
import zipfile

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

from .core import ArmKinematics, IKOptions, cartesian_target, pose_error
from .__main__ import DEMO_Q
from .model_config import CONFIG, selected_urdf

ROOT = Path(__file__).resolve().parents[1]
SIDES = ("left", "right")
DT = .001
CONTROL_DT = .02
KP = np.tile([200., 200., 100., 120., 60., 20., 20.], 2)
KD = np.tile([15., 15., 8., 8., 4., 1.5, 1.5], 2)
CASES = ("line_20mm", "circle_radius12mm", "rotation_5deg")


def write(path, data):
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def local_assets():
    if CONFIG.exists():
        return selected_urdf(collision=True)
    directory = ROOT/"models"
    archive = Path.home()/"Downloads"/"X2_URDF-v1.3.0.zip"
    simple = directory/"x2_ultra_simple_collision.urdf"
    if not simple.exists() or not (directory/"meshes"/"torso_plus_link.STL").exists():
        with zipfile.ZipFile(archive) as z:
            for member in z.namelist():
                prefix = "X2_URDF-v1.3.0/"
                if not member.startswith(prefix):
                    continue
                relative = Path(member[len(prefix):])
                if relative.is_absolute() or ".." in relative.parts:
                    raise ValueError("Invalid model archive path")
                if member.endswith("/x2_ultra_simple_collision.urdf") or ("/meshes/" in member and member.lower().endswith(".stl")):
                    output = directory/relative
                    output.parent.mkdir(parents=True, exist_ok=True)
                    if not output.exists():
                        output.write_bytes(z.read(member))
    return simple


def build_scene(folder, urdf=None, *, fixed_joint_positions=None):
    source = Path(urdf).resolve() if urdf is not None else local_assets()
    root = ET.parse(source).getroot()
    fixed_joint_positions = fixed_joint_positions or {}
    arms = {side: ArmKinematics(source, side) for side in SIDES}
    arm_names = [name for arm in arms.values() for name in arm.joint_names]
    efforts = {}
    locked = []
    fixed_rotations = {}
    for joint in root.findall("joint"):
        name = joint.attrib["name"]
        if name in arm_names:
            efforts[name] = float(joint.find("limit").get("effort"))
        elif joint.attrib["type"] != "fixed":
            locked.append(name)
            if name in fixed_joint_positions:
                if joint.attrib["type"] not in ("revolute", "continuous"):
                    raise ValueError("Expected rotary joint: "+name)
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                angle = fixed_joint_positions[name]
                fixed_rotations[name] = Rotation.from_rotvec(axis * (angle / np.linalg.norm(axis)))
            joint.set("type", "fixed")
            for tag in ("axis", "limit", "dynamics"):
                for item in joint.findall(tag):
                    joint.remove(item)
    if fixed_joint_positions.keys() - fixed_rotations.keys():
        raise ValueError("Measured fixed joints are missing from the model")
    compiler = root.find("mujoco/compiler")
    compiler.set("meshdir", "meshes")
    compiler.set("fusestatic", "false")
    compiler.set("balanceinertia", "true")
    assets = {}
    for mesh in root.findall(".//mesh"):
        asset_path = (source.parent/mesh.get("filename")).resolve()
        name = asset_path.name
        data = asset_path.read_bytes()
        if name in assets and assets[name] != data:
            raise ValueError("Ambiguous mesh basename: "+name)
        assets[name] = data
        mesh.set("filename", name)
    # MuJoCo's native mesh file loader does not support this Windows Unicode
    # workspace path. Supply the local mesh bytes through its virtual FS.
    imported = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    intermediate = folder/"imported_vendor_model.xml"
    # The XML save helper also uses native narrow paths: save to an ASCII temp
    # location then copy the bytes into the workspace.
    import tempfile
    with tempfile.TemporaryDirectory(prefix="x2_mjcf_") as tmp:
        temporary = Path(tmp)/"model.xml"
        mujoco.mj_saveLastXML(str(temporary), imported)
        intermediate.write_bytes(temporary.read_bytes())
    mjcf = ET.parse(intermediate).getroot()
    # mj_saveLastXML rounds body transforms; restore the exact URDF joint
    # origins so the physics plant and our IK retain identical coordinates.
    for joint in root.findall("joint"):
        child = joint.find("child").get("link")
        body = mjcf.find(f".//body[@name='{child}']")
        if body is None:
            raise RuntimeError(f"Missing imported body: {child}")
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz", "0 0 0") if origin is not None else "0 0 0", sep=" ")
        rpy = np.fromstring(origin.get("rpy", "0 0 0") if origin is not None else "0 0 0", sep=" ")
        rotation = Rotation.from_euler("xyz", rpy)
        if joint.attrib["name"] in fixed_rotations:
            rotation *= fixed_rotations[joint.attrib["name"]]
        quat = rotation.as_quat()[[3, 0, 1, 2]]
        body.set("pos", " ".join(format(v, ".17g") for v in xyz))
        body.set("quat", " ".join(format(v, ".17g") for v in quat))
    option = mjcf.find("option")
    if option is None:
        option = ET.SubElement(mjcf, "option")
    option.set("timestep", str(DT))
    option.set("integrator", "implicitfast")
    option.set("gravity", "0 0 -9.81")
    for joint in mjcf.findall(".//worldbody//joint"):
        joint.set("armature", "0.005")
        joint.set("damping", "0.03")
    for i, geom in enumerate(mjcf.findall(".//worldbody//geom")):
        if not geom.get("name"):
            geom.set("name", f"robot_geom_{i}")
    actuator = ET.SubElement(mjcf, "actuator")
    for name in arm_names:
        effort = efforts[name]
        ET.SubElement(actuator, "motor", name="motor_"+name, joint=name, gear="1",
                      ctrllimited="true", ctrlrange=f"{-effort} {effort}")
    visual = mjcf.find("visual")
    if visual is None:
        visual = ET.SubElement(mjcf, "visual")
    ET.SubElement(visual, "global", offwidth="960", offheight="720")
    ET.SubElement(visual, "headlight", ambient="0.45 0.45 0.45", diffuse="0.7 0.7 0.7", specular="0.2 0.2 0.2")
    asset = mjcf.find("asset")
    ET.SubElement(asset, "texture", name="ground_texture", type="2d", builtin="checker", width="256", height="256",
                  rgb1="0.85 0.88 0.91", rgb2="0.93 0.95 0.97")
    ET.SubElement(asset, "material", name="ground_material", texture="ground_texture", texrepeat="3 3", texuniform="true")
    world = mjcf.find("worldbody")
    ET.SubElement(world, "geom", name="floor", type="plane", pos="0 0 -0.73", size="2 2 .02", material="ground_material")
    ET.SubElement(world, "light", pos="1 -1 2", dir="-0.3 0.3 -1", diffuse="0.7 0.7 0.7")
    ET.SubElement(world, "light", pos="-1 1 1.5", dir="0.3 -0.3 -1", diffuse="0.4 0.4 0.4")
    exclusions = []
    policy_path = source.parent/"collision_policy.json"
    if policy_path.exists():
        exclusions = json.loads(policy_path.read_text(encoding="utf-8"))["excluded_pairs"]
        contact = mjcf.find("contact")
        if contact is None:
            contact = ET.SubElement(mjcf, "contact")
        for pair in exclusions:
            for key in ("body1", "body2"):
                if mjcf.find(f".//body[@name='{pair[key]}']") is None:
                    raise ValueError("Collision policy references an absent body: "+pair[key])
            ET.SubElement(contact, "exclude", body1=pair["body1"], body2=pair["body2"])
    scene = folder/"scene.xml"
    ET.ElementTree(mjcf).write(scene, encoding="unicode")
    model = mujoco.MjModel.from_xml_string(ET.tostring(mjcf, encoding="unicode"), assets)
    if model.nq != 14 or model.nu != 14:
        raise RuntimeError("The test must contain exactly 14 arm joints and actuators")
    metadata = dict(source=str(source), source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                    locked_joints=locked, active_joints=arm_names,
                    collision_model=("vendor simplified collision URDF" if urdf is None and not CONFIG.exists()
                                     else "selected compound/custom URDF; see model manifest"),
                    source_collision_elements=len(root.findall(".//collision")), contact_exclusions_added=exclusions,
                    timestep_s=DT, command_interval_s=CONTROL_DT, gravity_m_s2=[0, 0, -9.81],
                    base="fixed", tool_point="wrist_roll_link; no calibrated OmniPicker or connector",
                    servo="simulation PD plus exact model bias feedforward, torque clipped to URDF effort",
                    kp=KP.tolist(), kd=KD.tolist(), synthetic_armature_kg_m2=.005, synthetic_damping_Nm_s_rad=.03)
    return model, arms, metadata


def joint_indices(model, arms):
    names = [name for arm in arms.values() for name in arm.joint_names]
    ids = [model.joint(name).id for name in names]
    return np.array([model.jnt_qposadr[j] for j in ids]), np.array([model.jnt_dofadr[j] for j in ids])


def initialise(model, arms):
    data = mujoco.MjData(model)
    qpos, dof = joint_indices(model, arms)
    data.qpos[qpos] = np.r_[DEMO_Q["left"], DEMO_Q["right"]]
    mujoco.mj_forward(model, data)
    return data, qpos, dof


def actual_poses(model, data):
    torso_id = model.body("torso_link").id
    torso_r = data.xmat[torso_id].reshape(3, 3)
    torso_p = data.xpos[torso_id]
    poses = []
    for side in SIDES:
        body = model.body(side+"_wrist_roll_link").id
        t = np.eye(4)
        t[:3, :3] = torso_r.T @ data.xmat[body].reshape(3, 3)
        t[:3, 3] = torso_r.T @ (data.xpos[body]-torso_p)
        poses.append(t)
    return np.array(poses)


def penetrating_contacts(model, data):
    return [dict(geom1=model.geom(c.geom1).name, geom2=model.geom(c.geom2).name,
                 body1=model.body(model.geom_bodyid[c.geom1]).name,
                 body2=model.body(model.geom_bodyid[c.geom2]).name, penetration_m=float(-c.dist))
            for c in data.contact if c.dist < -1e-6]


def negative_contact_check(model, arms, folder):
    data, _, _ = initialise(model, arms)
    geom = next(i for i in range(model.ngeom) if model.body(model.geom_bodyid[i]).name == "left_elbow_link"
                and (model.geom_contype[i] or model.geom_conaffinity[i]))
    center = data.geom_xpos[geom]
    root = ET.parse(folder/"scene.xml").getroot()
    ET.SubElement(root.find("worldbody"), "geom", name="deliberate_test_obstacle", type="sphere",
                  size=".02", pos=" ".join(map(str, center)), rgba="1 .1 .1 1")
    assets = {p.name: p.read_bytes() for p in (ROOT/"models/meshes").glob("*.STL")}
    test_model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
    test_data, _, _ = initialise(test_model, arms)
    contacts = penetrating_contacts(test_model, test_data)
    detected = any("deliberate_test_obstacle" in (c["geom1"], c["geom2"]) for c in contacts)
    return dict(expected="detect intentionally overlapping external obstacle", passed=detected, contacts=contacts,
                scope="collision-engine negative control only; not a collision-avoidance planner")


def trajectory(case, starts, t, duration):
    fraction = float(np.clip(t/duration, 0, 1))
    smooth = 10*fraction**3-15*fraction**4+6*fraction**5
    out_back = np.sin(np.pi*smooth)**2
    theta = 2*np.pi*smooth
    goals = []
    for i, start in enumerate(starts):
        sign = 1 if i == 0 else -1
        if case == "line_20mm":
            dp = np.array([.020, sign*.005, .010])*out_back
            dr = np.deg2rad([0, sign*3, 0])*out_back
        elif case == "circle_radius12mm":
            dp = np.array([.012*np.sin(theta), sign*.012*(1-np.cos(theta)), 0])
            dr = np.deg2rad([0, 0, sign*2*np.sin(theta)])
        elif case == "rotation_5deg":
            dp = np.zeros(3)
            dr = np.deg2rad([sign*5, 3, sign*1])*out_back
        else:
            raise ValueError(case)
        goals.append(cartesian_target(start, dp, dr, "base"))
    return np.array(goals)


class Movie:
    def __init__(self, model, folder):
        self.model = model
        self.folder = folder
        self.renderer = mujoco.Renderer(model, height=720, width=960)
        self.writer = cv2.VideoWriter(str(folder/"cartesian_tracking.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 10., (960, 720))
        if not self.writer.isOpened():
            raise RuntimeError("Unable to open local video encoder")
        self.camera = mujoco.MjvCamera()
        self.camera.lookat[:] = [0, 0, .03]
        self.camera.distance = 1.95
        self.camera.azimuth = 140
        self.camera.elevation = -10
        self.gif_frames = []
        self.count = 0
        self.font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 22)

    def frame(self, data, goals, case, t, errors):
        self.renderer.update_scene(data, camera=self.camera)
        torso = self.model.body("torso_link").id
        rot = data.xmat[torso].reshape(3, 3)
        pos = data.xpos[torso]
        for i, target in enumerate(goals):
            for point, color, radius in ((pos+rot @ target[:3, 3], [.95, .3, .12, 1.], .008),
                                         (data.xpos[self.model.body(SIDES[i]+"_wrist_roll_link").id], [.1, .75, .45, 1.], .006)):
                scene = self.renderer.scene
                if scene.ngeom >= scene.maxgeom:
                    raise RuntimeError("Render geometry capacity exceeded")
                mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                    np.array([radius]*3), point, np.eye(3).ravel(), np.array(color))
                scene.ngeom += 1
        image = Image.fromarray(self.renderer.render())
        draw = ImageDraw.Draw(image)
        draw.rectangle((0, 0, 960, 91), fill=(246, 249, 252))
        draw.text((20, 10), "X2 ULTRA | Cartesian tracking in MuJoCo", font=self.font, fill=(28, 48, 68))
        draw.text((20, 41), f"{case}   t={t:4.1f}s   left {errors[0]*1000:.3f} mm   right {errors[1]*1000:.3f} mm", font=self.font, fill=(28, 48, 68))
        draw.rectangle((0, 650, 960, 720), fill=(246, 249, 252))
        draw.text((20, 659), "Fixed base | 14 dynamic arm joints | 50 Hz targets / 1 kHz physics", font=self.font, fill=(28, 48, 68))
        draw.text((20, 687), "Green: actual wrist   Orange: target | No connector assembly", font=self.font, fill=(28, 48, 68))
        rgb = np.array(image)
        self.writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        if self.count % 4 == 0:
            self.gif_frames.append(image.resize((640, 480)))
        if self.count == 60:
            image.save(self.folder/"simulation_preview.png")
        self.count += 1

    def close(self):
        self.writer.release()
        self.renderer.close()
        if self.gif_frames:
            self.gif_frames[0].save(self.folder/"simulation_preview.gif", save_all=True,
                                    append_images=self.gif_frames[1:], duration=400, loop=0, optimize=False)


def run_case(model, arms, case, duration, movie, folder):
    data, qidx, vidx = initialise(model, arms)
    initial_contacts = penetrating_contacts(model, data)
    if initial_contacts:
        return dict(case=case, success=False, reason="initial_collision", contacts=initial_contacts)
    starts = actual_poses(model, data)
    # Verify simplified collision file has identical arm kinematics to FK URDF.
    for i, side in enumerate(SIDES):
        if np.linalg.norm(pose_error(arms[side].fk(DEMO_Q[side]), starts[i])) > 1e-8:
            raise RuntimeError("Simulation and IK models disagree at initial pose")
    qref = data.qpos[qidx].copy()
    options = IKOptions(position_tolerance_m=2e-6, orientation_tolerance_rad=2e-5, max_seed_change_rad=.1)
    steps_per_command = round(CONTROL_DT/DT)
    intervals = round((duration+.5)/CONTROL_DT)
    records = []
    flags = []
    ik_calls = ik_successes = saturations = 0
    iterations = []
    started = time.perf_counter()
    for interval in range(intervals):
        t0, t1 = interval*CONTROL_DT, (interval+1)*CONTROL_DT
        next_goals = trajectory(case, starts, t1, duration)
        next_q = []
        for i, side in enumerate(SIDES):
            result = arms[side].ik(next_goals[i], qref[i*7:(i+1)*7], options)
            ik_calls += 1
            ik_successes += int(result.success)
            iterations.append(result.iterations)
            if not result.success:
                flags.append(dict(type="ik_failure", side=side, time_s=t1, detail=result.as_dict()))
                break
            next_q.extend(result.q_rad)
        if flags:
            break
        next_q = np.array(next_q)
        velocity_ref = (next_q-qref)/CONTROL_DT
        for k in range(steps_per_command):
            t = t0+(k+1)*DT
            alpha = (k+1)/steps_per_command
            command = (1-alpha)*qref+alpha*next_q
            torque = data.qfrc_bias[vidx]+KP*(command-data.qpos[qidx])+KD*(velocity_ref-data.qvel[vidx])
            clipped = np.clip(torque, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])
            saturations += int(np.any(np.abs(torque-clipped) > 1e-8))
            data.ctrl[:] = clipped
            mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)
            measured = actual_poses(model, data)
            desired = trajectory(case, starts, t, duration)
            error = np.array([pose_error(goal, actual) for goal, actual in zip(desired, measured)])
            position_error = np.linalg.norm(error[:, :3], axis=1)
            angle_error = np.linalg.norm(error[:, 3:], axis=1)
            contacts = penetrating_contacts(model, data)
            q = data.qpos[qidx].copy()
            low = np.r_[arms["left"].lower, arms["right"].lower]
            high = np.r_[arms["left"].upper, arms["right"].upper]
            if not np.isfinite(q).all() or not np.isfinite(data.qvel[vidx]).all():
                flags.append(dict(type="nonfinite", time_s=t))
            if np.any(q < low-1e-6) or np.any(q > high+1e-6):
                flags.append(dict(type="joint_limit", time_s=t))
            if contacts:
                flags.append(dict(type="collision", time_s=t, contacts=contacts))
            records.append(dict(time=t, q=q, qref=command.copy(), dq=data.qvel[vidx].copy(), torque=clipped.copy(),
                                actual=measured, target=desired, position_error=position_error, angle_error=angle_error,
                                contact_count=len(contacts)))
            if movie and k == steps_per_command-1 and interval % 5 == 0:
                movie.frame(data, desired, case, t, position_error)
            if flags:
                break
        qref = next_q
        if interval % 100 == 0:
            print(f"PROGRESS {case} {data.time:.2f}s / {duration+.5:.2f}s", flush=True)
        if flags:
            break
    if records:
        arrays = {key: np.array([row[key] for row in records]) for key in records[0]}
        np.savez_compressed(folder/(case+".npz"), **arrays)
        position_max = arrays["position_error"].max(axis=0)
        angle_max = arrays["angle_error"].max(axis=0)
        rms = np.sqrt((arrays["position_error"]**2).mean(axis=0))
        margin = np.minimum(arrays["q"]-low, high-arrays["q"]).min()
        passed = not flags and np.max(position_max) < .001 and np.max(angle_max) < np.deg2rad(.2) and saturations == 0
        result = dict(case=case, success=bool(passed), simulated_time_s=float(data.time), samples=len(records),
                      maximum_position_error_mm=(position_max*1000).tolist(), position_rmse_mm=(rms*1000).tolist(),
                      maximum_orientation_error_deg=np.degrees(angle_max).tolist(),
                      minimum_joint_limit_margin_rad=float(margin), maximum_joint_speed_rad_s=float(np.max(np.abs(arrays["dq"]))),
                      maximum_actuator_torque_Nm=float(np.max(np.abs(arrays["torque"]))),
                      contact_samples=int(np.count_nonzero(arrays["contact_count"])), torque_saturated_physics_steps=saturations,
                      ik_calls=ik_calls, ik_successes=ik_successes, max_ik_iterations=max(iterations),
                      failures=flags, wall_time_s=time.perf_counter()-started, runtime_qpos_writes=0)
    else:
        result = dict(case=case, success=False, failures=flags, ik_calls=ik_calls)
    write(folder/(case+"_result.json"), result)
    print(json.dumps(result, ensure_ascii=True), flush=True)
    return result


def make_plot(folder, results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(3, 3, figsize=(14, 10), constrained_layout=True)
    for row, result in enumerate(results):
        path = folder/(result["case"]+".npz")
        if not path.exists():
            continue
        with np.load(path) as a:
            t = a["time"]
            for i, side in enumerate(SIDES):
                axes[row, 0].plot(t, a["position_error"][:, i]*1000, label=side)
                axes[row, 1].plot(t, np.degrees(a["angle_error"][:, i]), label=side)
                target = (a["target"][:, i, :3, 3]-a["target"][0, i, :3, 3])*1000
                actual = (a["actual"][:, i, :3, 3]-a["target"][0, i, :3, 3])*1000
                if i == 0:
                    for j, axis in enumerate("xyz"):
                        axes[row, 2].plot(t, target[:, j], "--", linewidth=2, label=axis+" target")
                        axes[row, 2].plot(t, actual[:, j], linewidth=1, label=axis+" actual")
        for col, title in enumerate(("Position error [mm]", "Orientation error [deg]", "Left wrist displacement [mm]")):
            axes[row, col].set_title(result["case"]+" | "+title, fontsize=10)
            axes[row, col].set_xlabel("Simulation time [s]")
            axes[row, col].grid(alpha=.25)
            axes[row, col].legend(fontsize=7, ncol=2)
    figure.suptitle("X2 Ultra Cartesian tracking | fixed base | actual MuJoCo dynamics\nWrist reference points; simulation servo and bias feedforward; no connector assembly", fontsize=14)
    figure.savefig(folder/"tracking_results.png", dpi=150)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"reports/cartesian_simulation")
    parser.add_argument("--duration", type=float, default=6.)
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args()
    if not np.isfinite(args.duration) or args.duration < 2 or args.duration > 30:
        raise ValueError("duration must be 2..30 seconds per case")
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    if (folder/"summary.json").exists():
        raise FileExistsError("Existing results are preserved; choose a new --output directory")
    model, arms, metadata = build_scene(folder)
    protocol = dict(cases=list(CASES), duration_per_case_s=args.duration, settle_tail_s=.5,
                    position_error_limit_mm=1., orientation_error_limit_deg=.2,
                    limits_from="original arm URDF", measured_at_physics_rate_Hz=1000,
                    required_penetrating_contacts=0, required_torque_saturations=0,
                    initialisation="one qpos initialisation per independent case; no qpos edits during dynamics",
                    model=metadata, robot_commands_sent=False)
    write(folder/"protocol.json", protocol)
    negative = negative_contact_check(model, arms, folder)
    write(folder/"contact_negative_control.json", negative)
    movie = None if args.no_render else Movie(model, folder)
    results = []
    try:
        for case in CASES:
            results.append(run_case(model, arms, case, args.duration, movie, folder))
    finally:
        if movie:
            movie.close()
    summary = dict(success=bool(all(r["success"] for r in results) and negative["passed"]),
                   cases=results, contact_negative_control_passed=negative["passed"],
                   arm_order=list(SIDES), physics_step_s=DT, robot_commands_sent=False,
                   runtime_joint_teleport=False, simulated_gravity_compensation="exact model bias feedforward only",
                   limitations=["Fixed base and locked waist/head/legs; no balance controller",
                                "Vendor simplified collision shapes; not calibrated OmniPicker geometry",
                                "Reference point is wrist origin; no plug/socket or force-estimation test",
                                "Simulation servo gains, damping, armature and bias model are not hardware identified",
                                "Three development trajectories, not a broad reachability or safety benchmark"])
    write(folder/"summary.json", summary)
    make_plot(folder, results)
    print("SUMMARY", json.dumps(summary, ensure_ascii=True), flush=True)
    return 0 if summary["success"] else 2


if __name__ == "__main__":
    sys.exit(main())
