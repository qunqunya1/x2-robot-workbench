"""Physical validation of dual-arm Cartesian springs and release recovery."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .cartesian_impedance import DualArmCartesianImpedance
from .pinocchio_backend import PinocchioDynamics
from .simulate import ROOT, DT, SIDES, build_scene, initialise, penetrating_contacts, write
from .simulate_wrench import smooth

CASES = [
    dict(name="pose_tracking", kind="track", stiffness_N_m=300., duration=6., control_hz=1000),
    dict(name="soft_push_release", kind="push", stiffness_N_m=150., duration=8., control_hz=1000),
    dict(name="stiff_push_release", kind="push", stiffness_N_m=600., duration=8., control_hz=1000),
    dict(name="six_axis_push_release", kind="six", stiffness_N_m=300., duration=8., control_hz=1000),
    dict(name="control250_push_release", kind="push", stiffness_N_m=300., duration=8., control_hz=250),
]


def target_load(case, t, starts):
    targets = {s: p.copy() for s, p in starts.items()}
    load = np.zeros((2, 6))
    if case["kind"] == "track":
        amount = float(smooth((t-.4)/2.))
        for i, side in enumerate(SIDES):
            local_delta = np.array([.008, -.003, .004]) if i == 0 else np.array([-.006, .003, .005])
            rotvec = np.deg2rad([2., -1., 1.])*(1 if i == 0 else -1)
            targets[side][:3, 3] += starts[side][:3, :3] @ local_delta*amount
            targets[side][:3, :3] = starts[side][:3, :3] @ Rotation.from_rotvec(rotvec*amount).as_matrix()
    else:
        amount = float(smooth((t-1.)/.4)) if t < 5 else float(1-smooth((t-5.)/.4))
        if case["kind"] == "push":
            load[0, 0], load[1, 1] = 2.*amount, -2.*amount
        else:
            load[:] = np.array([[1.2, -.8, .6, .12, -.1, .08], [-.9, .7, .5, -.1, .08, -.12]])*amount
    return targets, load


def run(model, arms, case, transforms, folder):
    data, qi, vi = initialise(model, arms)
    if penetrating_contacts(model, data):
        raise RuntimeError("Initial collision")
    dynamics = PinocchioDynamics(rotor_inertia=.005, viscous_damping=.03, tip_from_tcp=transforms)
    q0 = data.qpos[qi].copy()
    starts = {s: dynamics.pose(q0, s) for s in SIDES}
    stiffness = np.r_[np.ones(3)*case["stiffness_N_m"], np.ones(3)*5.]
    damping = np.r_[np.ones(3)*(30. if case["stiffness_N_m"] <= 300 else 45.), np.ones(3)*.7]
    controller = DualArmCartesianImpedance(dynamics, stiffness=stiffness, damping=damping, q_rest=q0)
    stride = round(1/(case["control_hz"]*DT))
    body_ids = [model.body(s+"_wrist_roll_link").id for s in SIDES]
    torso = model.body("torso_link").id
    records, invalid = [], 0
    held = None
    for step in range(round(case["duration"]/DT)):
        t = step*DT
        q, dq = data.qpos[qi].copy(), data.qvel[vi].copy()
        targets, applied = target_load(case, t, starts)
        if step % stride == 0:
            held = controller.compute(q, dq, targets)
            invalid += int(not held.valid)
        total_request = held.kp*(held.q_target_rad-q)-held.kd*dq+held.torque_extra_Nm
        clipped = np.clip(total_request, -dynamics.effort_limits, dynamics.effort_limits)
        if np.max(np.abs(clipped-total_request)) > 1e-8:
            raise RuntimeError("Firmware total torque saturation in "+case["name"])
        data.ctrl[:] = clipped
        data.qfrc_applied[:] = 0
        # Only the plant/evaluator sees imposed load or live geometry.
        # Controller input is joint encoders, desired poses and its URDF.
        r_torso = data.xmat[torso].reshape(3, 3)
        for i, (side, body) in enumerate(zip(SIDES, body_ids)):
            point = data.xpos[body]+data.xmat[body].reshape(3, 3) @ transforms[side][:3, 3]
            reference_rotation = r_torso @ targets[side][:3, :3]
            mujoco.mj_applyFT(model, data, reference_rotation @ applied[i, :3],
                              reference_rotation @ applied[i, 3:], point, body, data.qfrc_applied)
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        if penetrating_contacts(model, data):
            raise RuntimeError("Unexpected collision in "+case["name"])
        if not np.isfinite(data.qpos[qi]).all() or np.any(data.qpos[qi] < dynamics.lower) or np.any(data.qpos[qi] > dynamics.upper):
            raise RuntimeError("Invalid or out-of-limit joint state")
        if step % 5 == 0:
            displacement = []
            # Evaluation uses actual plant geometry, independent of Pinocchio.
            torso_r = data.xmat[torso].reshape(3, 3)
            torso_p = data.xpos[torso]
            for i, (side, body) in enumerate(zip(SIDES, body_ids)):
                current_r = torso_r.T @ data.xmat[body].reshape(3, 3) @ transforms[side][:3, :3]
                current_p = torso_r.T @ (data.xpos[body]+data.xmat[body].reshape(3, 3) @ transforms[side][:3, 3]-torso_p)
                ref = targets[side]
                displacement.append(np.r_[ref[:3, :3].T @ (current_p-ref[:3, 3]),
                                           ref[:3, :3].T @ Rotation.from_matrix(current_r @ ref[:3, :3].T).as_rotvec()])
            records.append(dict(time=float(data.time), q=data.qpos[qi].copy(), dq=data.qvel[vi].copy(),
                                displacement=np.array(displacement), external_load_evaluation_only=applied,
                                equilibrium_prediction_evaluation_only=applied/stiffness,
                                target=np.array([targets[s] for s in SIDES]),
                                commanded_total=clipped.copy(), torque_extra=held.torque_extra_Nm,
                                commanded_kp=held.kp, commanded_kd=held.kd,
                                task_wrench=held.wrench_desired_axes))
    arrays = {k: np.array([r[k] for r in records]) for k in records[0]}
    np.savez_compressed(folder/(case["name"]+".npz"), **arrays)
    tail = arrays["time"] >= case["duration"]-.5
    mean_tail = arrays["displacement"][tail].mean(axis=0)
    final_position = np.linalg.norm(mean_tail[:, :3], axis=1)
    final_angle = np.linalg.norm(mean_tail[:, 3:], axis=1)
    equilibrium = None
    if case["kind"] != "track":
        plateau = (arrays["time"] >= 3.5) & (arrays["time"] <= 4.8)
        actual = arrays["displacement"][plateau].mean(axis=0)
        expected = arrays["equilibrium_prediction_evaluation_only"][plateau].mean(axis=0)
        eq_error = actual-expected
        equilibrium = dict(actual_displacement=actual.tolist(), expected_displacement=expected.tolist(),
                           translation_error_mm=(np.linalg.norm(eq_error[:, :3], axis=1)*1000).tolist(),
                           rotation_error_deg=np.degrees(np.linalg.norm(eq_error[:, 3:], axis=1)).tolist())
    passed = (not invalid and np.max(final_position) < .0005 and np.max(final_angle) < np.deg2rad(.5))
    if equilibrium:
        passed = passed and max(equilibrium["translation_error_mm"]) < .7 and max(equilibrium["rotation_error_deg"]) < .3
    result = dict(case=case, success=bool(passed), invalid_command_updates=invalid,
                  tail_position_error_mm=(final_position*1000).tolist(),
                  tail_orientation_error_deg=np.degrees(final_angle).tolist(), equilibrium=equilibrium,
                  max_total_joint_torque_Nm=float(np.max(np.abs(arrays["commanded_total"]))),
                  runtime_plant_qpos_writes=0, unexpected_contacts=0, torque_saturation_steps=0)
    write(folder/(case["name"]+"_result.json"), result)
    print("IMPEDANCE", json.dumps(result), flush=True)
    return result


def plots(folder):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), constrained_layout=True)
    for name, label in (("soft_push_release", "K=150 N/m"), ("stiff_push_release", "K=600 N/m"),
                        ("control250_push_release", "K=300 N/m, 250 Hz")):
        with np.load(folder/(name+".npz")) as d:
            for i, axis in ((0, 0), (1, 1)):
                axes[0, i].plot(d["time"], d["displacement"][:, i, axis]*1000, label=label)
                if name == "soft_push_release":
                    axes[1, i].plot(d["time"], d["external_load_evaluation_only"][:, i, axis], color="black")
    for i, side in enumerate(SIDES):
        axes[0, i].set_title(side+" tool: imposed load, compliance, release")
        axes[0, i].set_ylabel("Tool displacement along loaded axis [mm]")
        axes[0, i].legend(fontsize=8)
        axes[1, i].set_ylabel("Applied force [N] (evaluation only)")
        for ax in axes[:, i]:
            ax.set_xlabel("Time [s]"); ax.grid(alpha=.25)
    fig.suptitle("Dual-arm Cartesian impedance | OmniPicker mount reference\nTorque control via q_target / joint PD / extra torque interface")
    fig.savefig(folder/"compliance_comparison.png", dpi=150); plt.close(fig)
    with np.load(folder/"six_axis_push_release.npz") as d:
        fig, axes = plt.subplots(6, 2, figsize=(12, 12), constrained_layout=True)
        for i, side in enumerate(SIDES):
            for k, label in enumerate(("x", "y", "z", "rx", "ry", "rz")):
                scale = 1000 if k < 3 else 180/np.pi
                ax = axes[k, i]
                ax.plot(d["time"], d["displacement"][:, i, k]*scale, label="Actual")
                ax.plot(d["time"], d["equilibrium_prediction_evaluation_only"][:, i, k]*scale, "k--", label="Static F/K or M/K")
                ax.set_ylabel(label+(" [mm]" if k < 3 else " [deg]"))
                ax.set_xlabel("Time [s]"); ax.grid(alpha=.25)
                if k == 0:
                    ax.set_title(side+" arm"); ax.legend(fontsize=8)
        fig.suptitle("Six-axis compliant deflection and recovery | fixed target tool axes")
        fig.savefig(folder/"six_axis_compliance.png", dpi=140); plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"reports/cartesian_impedance")
    folder = parser.parse_args().output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    if (folder/"protocol.json").exists():
        raise FileExistsError("Use a fresh --output folder; previous tests are preserved")
    cfg = json.loads((ROOT/"configs/virtual_flange_sensor.json").read_text(encoding="utf-8"))
    transforms = {s: np.asarray(cfg["wrist_from_sensor"][s], float) for s in SIDES}
    model, arms, metadata = build_scene(folder)
    protocol = dict(cases=CASES, model=metadata, tool_reference="configured OmniPicker mount, not calibrated grasp TCP",
                    stiffness_axes="desired tool axes", rotational_stiffness_Nm_rad=[5]*3,
                    firmware_contract="Kp*(q_target-q)-Kd*dq+torque_extra", joint_kp=0, joint_kd=.05,
                    controller_observations=["q", "dq"], external_load_only_used_for_plant_and_evaluation=True,
                    thresholds=dict(return_position_m=.0005, return_angle_deg=.5, equilibrium_translation_mm=.7,
                                    equilibrium_rotation_deg=.3), robot_commands_sent=False)
    write(folder/"protocol.json", protocol)
    results = [run(model, arms, c, transforms, folder) for c in CASES]
    summary = dict(success=all(r["success"] for r in results), results=results,
                   total_physics_time_s=sum(c["duration"] for c in CASES), robot_commands_sent=False,
                   scope="fixed base, matched model, fixed gripper aperture; no contact assembly or hardware validation")
    write(folder/"summary.json", summary)
    plots(folder)
    sources = [Path(__file__), ROOT/"x2_kinematics/cartesian_impedance.py",
               ROOT/"x2_kinematics/pinocchio_backend.py", ROOT/"configs/active_robot_model.json",
               ROOT/"configs/virtual_flange_sensor.json"]
    write(folder/"source_hashes.json", {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    print("SUMMARY", json.dumps(dict(success=summary["success"], output=str(folder))), flush=True)
    return 0 if summary["success"] else 2


if __name__ == "__main__":
    sys.exit(main())
