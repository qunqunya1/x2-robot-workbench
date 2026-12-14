"""Pinocchio gravity/wrench computations driving an independent MuJoCo plant."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import platform
import sys
import time

import mujoco
import numpy as np
import pinocchio as pin

from .gravity_compensation import GravityCompensator
from .pinocchio_backend import PinocchioDynamics
from .simulate import ROOT, SIDES, DT, KP, KD, build_scene, initialise, actual_poses, penetrating_contacts, write
from .simulate_wrench import CASES, METHODS, run_case, plots
from .wrench import impedance_torque

POSTURES = {
    "nominal": [[-.4, .7, .2, -1., .1, .1, .1], [-.4, -.7, -.2, -1., -.1, .1, -.1]],
    "forward": [[-.6, .5, .3, -.8, .1, .05, .1], [-.6, -.5, -.3, -.8, -.1, .05, -.1]],
    "wide": [[-.2, .9, .05, -1.25, .2, .15, .05], [-.2, -.9, -.05, -1.25, -.2, .15, -.05]],
}
GRAVITY_MODES = ("pd_only", "pd_plus_pin_gravity")


def pin_backend():
    # Explicit motor assumptions match the previous simulated plant. Pinocchio
    # itself has no access to MuJoCo model/data objects or applied load arrays.
    return PinocchioDynamics(rotor_inertia=.005, viscous_damping=.03)


def gravity_trial(model, arms, posture_name, q_start, mode, folder, duration=3., dynamics=None):
    plant, qi, vi = initialise(model, arms)
    target = np.asarray(q_start, dtype=float).ravel()
    plant.qpos[qi] = target  # Trial setup only, before integration starts.
    mujoco.mj_forward(model, plant)
    initial_contacts = penetrating_contacts(model, plant)
    if initial_contacts:
        result = dict(posture=posture_name, mode=mode, physics_valid=False, holding_target_passed=False,
                      failures=[dict(type="initial_collision", contacts=initial_contacts)])
        write(folder/f"gravity_{posture_name}_{mode}_result.json", result)
        return result
    starts = actual_poses(model, plant)
    compensator = GravityCompensator(dynamics if dynamics is not None else pin_backend())
    extra = np.zeros(14)
    rows, failures = [], []
    max_position = np.zeros(2)
    max_joint = 0.
    saturation_steps = 0
    begin = time.perf_counter()
    for step in range(round(duration/DT)):
        q, dq = plant.qpos[qi].copy(), plant.qvel[vi].copy()
        if step % 20 == 0:
            extra = compensator.compute(q) if mode == "pd_plus_pin_gravity" else np.zeros(14)
        torque = np.concatenate([impedance_torque(q[s], dq[s], target[s], KP[s], KD[s], extra[s])
                                 for s in (slice(0, 7), slice(7, 14))])
        plant.ctrl[:] = np.clip(torque, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])
        saturation_steps += int(np.any(np.abs(torque-plant.ctrl) > 1e-8))
        mujoco.mj_step(model, plant)
        mujoco.mj_forward(model, plant)
        measured = actual_poses(model, plant)
        error = np.linalg.norm(measured[:, :3, 3]-starts[:, :3, 3], axis=1)
        q_now = plant.qpos[qi].copy()
        joint_error = np.abs(q_now-target)
        max_position = np.maximum(max_position, error)
        max_joint = max(max_joint, float(joint_error.max()))
        contacts = penetrating_contacts(model, plant)
        if contacts:
            failures.append(dict(type="collision", time_s=float(plant.time), contacts=contacts))
        if not np.isfinite(q_now).all() or not np.isfinite(plant.qvel[vi]).all():
            failures.append(dict(type="nonfinite", time_s=float(plant.time)))
        if np.any(q_now < compensator.dynamics.lower-1e-6) or np.any(q_now > compensator.dynamics.upper+1e-6):
            failures.append(dict(type="joint_limit", time_s=float(plant.time)))
        if step % 5 == 0:
            rows.append(dict(time=float(plant.time), q=q_now, dq=plant.qvel[vi].copy(), q_target=target.copy(),
                             torque_extra=extra.copy(), torque_total=plant.ctrl.copy(), position_error_m=error,
                             joint_error_rad=joint_error, actual_pose=measured))
        if failures:
            break
    arrays = {key: np.array([row[key] for row in rows]) for key in rows[0]}
    np.savez_compressed(folder/f"gravity_{posture_name}_{mode}.npz", **arrays)
    tail = arrays["time"] >= duration-.5
    physics_valid = not failures and len(rows) == round(duration/DT)/5 and not saturation_steps
    result = dict(posture=posture_name, mode=mode, physics_valid=bool(physics_valid),
                  holding_target_passed=bool(physics_valid and np.max(max_position) < .0005),
                  max_wrist_displacement_mm=(max_position*1000).tolist(),
                  final_wrist_displacement_mm=(arrays["position_error_m"][-1]*1000).tolist(),
                  tail_wrist_displacement_rmse_mm=(np.sqrt(np.mean(arrays["position_error_m"][tail]**2, axis=0))*1000).tolist(),
                  max_joint_error_deg=float(np.degrees(max_joint)),
                  final_max_joint_error_deg=float(np.degrees(arrays["joint_error_rad"][-1].max())),
                  torque_saturation_steps=saturation_steps, failures=failures,
                  runtime_plant_qpos_writes=0, wall_time_s=time.perf_counter()-begin)
    write(folder/f"gravity_{posture_name}_{mode}_result.json", result)
    print("GRAVITY", json.dumps(result, ensure_ascii=True), flush=True)
    return result


def gravity_plot(folder):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 2, figsize=(12, 9), constrained_layout=True)
    for row, posture in enumerate(POSTURES):
        for mode, color in (("pd_only", "#d67a32"), ("pd_plus_pin_gravity", "#2769a5")):
            path = folder/f"gravity_{posture}_{mode}.npz"
            if not path.exists():
                continue
            with np.load(path) as data:
                for side in range(2):
                    axes[row, side].plot(data["time"], data["position_error_m"][:, side]*1000,
                                         label=mode, color=color)
        for side in range(2):
            axes[row, side].set_title(posture+" | "+SIDES[side]+" arm")
            axes[row, side].set_xlabel("Time [s]"); axes[row, side].set_ylabel("Wrist drift [mm]")
            axes[row, side].grid(alpha=.25); axes[row, side].legend(fontsize=8)
    fig.suptitle("Gravity compensation: identical joint PD, feedforward off vs Pinocchio g(q)\nFixed-base MuJoCo dynamics; no calibrated tool load or hardware validation", fontsize=13)
    fig.savefig(folder/"gravity_compensation_comparison.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"reports/pinocchio_gravity_wrench")
    args = parser.parse_args()
    folder = args.output.resolve(); folder.mkdir(parents=True, exist_ok=True)
    if (folder/"protocol.json").exists():
        raise FileExistsError("Preserve existing trials; choose a new --output directory")
    model, arms, model_metadata = build_scene(folder)
    config = dict(sample_interval_s=.005, command_interval_s=.02, actuator_torque_window_sampling_interval_s=.001,
                  acceleration_lpf_hz=20., wrench_lpf_hz=10., damping_m=.0001,
                  characteristic_length_m=.1, max_scaled_condition=100.,
                  noise_seed=2026102907, noise_q_std_rad=.0001, noise_dq_std_rad_s=.001, noise_tau_std_Nm=.01,
                  force_rmse_limit_N=.15, moment_rmse_limit_Nm=.015)
    protocol = dict(pinocchio=pin_backend().metadata(), mujoco_version=mujoco.__version__,
                    python_version=sys.version, platform=platform.platform(), model=model_metadata,
                    gravity_modes=list(GRAVITY_MODES), initial_postures=POSTURES,
                    gravity_duration_s=3., gravity_maximum_wrist_drift_limit_mm=.5,
                    gravity_control="same per-joint Kp/Kd and fixed q_des; tau_extra=0 or Pinocchio g(q), updated at 50Hz",
                    wrench_control="tau=Kp*(q_des-q)-Kd*dq+Pinocchio_g(q_sampled), no full bias feedforward",
                    wrench_cases=[dict(name=name, duration_s=duration) for name, duration in CASES],
                    wrench_methods=list(METHODS), config=config,
                    independent_computation="Plant: MuJoCo. Deployable gravity/dynamics/Jacobian: Pinocchio only.",
                    oracle_scope="MuJoCo dynamics plus simulator acceleration used only in explicit oracle diagnostic channel",
                    static_evaluation_window="pulse local time .40.. .70s; all transient errors also reported",
                    moving_evaluation_window="all samples after first .1s",
                    limitations=["same source URDF across two engines", "matched synthetic rotor inertia/damping",
                                 "fixed base/waist/legs; no balance", "no calibrated OmniPicker/workpiece load",
                                 "ideal torque actuator and synchronized telemetry; no firmware identification"], robot_commands_sent=False)
    protocol["model"]["servo"] = protocol["wrench_control"]
    write(folder/"protocol.json", protocol)
    gravity = [gravity_trial(model, arms, name, posture, mode, folder)
               for name, posture in POSTURES.items() for mode in GRAVITY_MODES]
    wrench = [run_case(model, arms, name, duration, folder, config, backend_factory=pin_backend)
              for name, duration in CASES]
    gravity_ok = all(row["physics_valid"] for row in gravity) and all(row["holding_target_passed"] for row in gravity if row["mode"] == "pd_plus_pin_gravity")
    summary = dict(success=bool(gravity_ok and all(row["success"] for row in wrench)),
                   pinocchio_version=pin.__version__, gravity_results=gravity, wrench_results=wrench,
                   limitations=protocol["limitations"], robot_commands_sent=False)
    write(folder/"summary.json", summary)
    gravity_plot(folder); plots(folder)
    sources = [Path(__file__), ROOT/"x2_kinematics/pinocchio_backend.py", ROOT/"x2_kinematics/gravity_compensation.py",
               ROOT/"x2_kinematics/simulate_wrench.py", ROOT/"x2_kinematics/wrench.py", ROOT/"models/x2_ultra.urdf"]
    write(folder/"source_hashes.json", {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in sources})
    print("SUMMARY", json.dumps(dict(success=summary["success"], output=str(folder)), ensure_ascii=True), flush=True)
    return 0 if summary["success"] else 2


if __name__ == "__main__":
    sys.exit(main())
