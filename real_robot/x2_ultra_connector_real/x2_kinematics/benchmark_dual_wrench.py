"""Dual-arm streaming wrench benchmark: independent loads, motion and rates."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
import pinocchio as pin

from .dual_wrench import DualArmWrenchEstimator, JointFeedback
from .flange_sensor import VirtualFlangeSensorEstimator
from .pinocchio_backend import PinocchioDynamics
from .simulate import ROOT, SIDES, DT, KP, KD, build_scene, initialise, penetrating_contacts, write
from .simulate_pinocchio import POSTURES
from .simulate_wrench import smooth
from .wrench import impedance_torque

CASES = [
    dict(name="left_only", posture="nominal", mode="left", duration=12.6, feedback_hz=1000, window_s=.005),
    dict(name="right_only", posture="nominal", mode="right", duration=12.6, feedback_hz=1000, window_s=.005),
    dict(name="both_independent", posture="nominal", mode="both", duration=12.6, feedback_hz=1000, window_s=.005),
    dict(name="forward_both", posture="forward", mode="both", duration=12.6, feedback_hz=1000, window_s=.005),
    dict(name="wide_both", posture="wide", mode="both", duration=12.6, feedback_hz=1000, window_s=.005),
    dict(name="moving_both", posture="nominal", mode="moving", duration=6., feedback_hz=1000, window_s=.005),
    dict(name="moving_no_load", posture="nominal", mode="no_load", duration=6., feedback_hz=1000, window_s=.005),
    dict(name="offset_tcp_moving", posture="nominal", mode="moving", duration=6., feedback_hz=1000, window_s=.005, tcp_offset_m=[.01, -.015, .08]),
    dict(name="feedback500_moving", posture="nominal", mode="moving", duration=6., feedback_hz=500, window_s=.010),
]


def profile(case, t, nominal):
    q_des = nominal.copy()
    loads = np.zeros((2, 6))
    plateau, phase = False, -1
    mode = case["mode"]
    if mode in ("left", "right", "both"):
        elapsed = t-.3
        if 0 <= elapsed < 12:
            phase = min(11, int(elapsed))
            u = elapsed-phase
            axis, sign = phase//2, 1. if phase % 2 == 0 else -1.
            envelope = float(smooth(u/.15)) if u < .15 else (1. if u < .7 else float(1-smooth((u-.7)/.15)))
            if mode in ("left", "both"):
                loads[0, axis] = sign*(2. if axis < 3 else .08)*envelope
            if mode in ("right", "both"):
                right_axis = axis if mode == "right" else (axis+1) % 6
                loads[1, right_axis] = -sign*(1.6 if right_axis < 3 else .06)*envelope
            plateau = .4 <= u <= .65
    else:
        s = float(smooth((t-.3)/5.4))
        angle = 2*np.pi*s
        q_des += np.tile([.05, .03, -.04, .04, .03, .015, -.02], 2)*np.sin(angle)
        if mode == "moving":
            envelope = np.sin(np.pi*s)**2
            loads[0] = np.r_[[1.2*np.sin(angle), -.8*np.cos(angle), .6*np.sin(.7*angle)],
                              [.04, .03*np.sin(2*angle), -.05*np.cos(angle)]]*envelope
            loads[1] = np.r_[[.7*np.cos(.8*angle), .9*np.sin(1.2*angle), -np.cos(.6*angle)],
                              [-.03*np.sin(angle), .05*np.cos(angle), .02]]*envelope
    return q_des, loads, plateau, phase


def backend(case):
    transforms = None
    if "tcp_offset_m" in case:
        t = np.eye(4); t[:3, 3] = case["tcp_offset_m"]
        transforms = {"left": t, "right": t}
    return PinocchioDynamics(urdf=case.get("dynamics_urdf"), rotor_inertia=.005, viscous_damping=.03, tip_from_tcp=transforms)


def arm_metrics(estimate, truth, mask):
    error = estimate[mask]-truth[mask]
    report = {}
    for i, side in enumerate(SIDES):
        component_rmse = np.sqrt(np.mean(error[:, i]**2, axis=0))
        force = np.linalg.norm(error[:, i, :3], axis=1)
        moment = np.linalg.norm(error[:, i, 3:], axis=1)
        report[side] = dict(force_rmse_N=float(np.sqrt(np.mean(force**2))), moment_rmse_Nm=float(np.sqrt(np.mean(moment**2))),
                            peak_force_error_N=float(force.max()), peak_moment_error_Nm=float(moment.max()),
                            component_rmse=component_rmse.tolist())
    return report


def run_case(model, arms, case, folder, seed):
    plant, qi, vi = initialise(model, arms)
    nominal = np.array(POSTURES[case["posture"]]).ravel()
    plant.qpos[qi] = nominal
    mujoco.mj_forward(model, plant)
    if penetrating_contacts(model, plant):
        raise RuntimeError("Initial collision in predeclared case "+case["name"])
    control_model = backend(case)
    local_sensor = case.get("output_frame") == "sensor"
    def make_estimator():
        settings = dict(window_s=case["window_s"], max_sample_gap_s=.004)
        if local_sensor:
            return VirtualFlangeSensorEstimator(backend(case), wrist_from_sensor=case["wrist_from_sensor"],
                                                sensor_convention=case.get("sensor_convention", "environment_on_robot"),
                                                calibration_confirmed=False, **settings)
        return DualArmWrenchEstimator(backend(case), **settings)
    estimators = [make_estimator() for _ in range(2)]
    rng = np.random.default_rng(seed)
    desired, extra = nominal.copy(), control_model.gravity(nominal)
    body_ids = [model.body(side+"_wrist_roll_link").id for side in SIDES]
    torso_id = model.body("torso_link").id
    stride = round(1/(case["feedback_hz"]*DT))
    rows = []
    saturations = 0
    start = time.perf_counter()
    for step in range(round(case["duration"]/DT)):
        t = step*DT
        q, dq = plant.qpos[qi].copy(), plant.qvel[vi].copy()
        if step % 20 == 0:
            desired = profile(case, t, nominal)[0]
            extra = control_model.gravity(q)
        requested = np.concatenate([impedance_torque(q[s], dq[s], desired[s], KP[s], KD[s], extra[s])
                                    for s in (slice(0, 7), slice(7, 14))])
        plant.ctrl[:] = np.clip(requested, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])
        saturation = np.any(np.abs(requested-plant.ctrl).reshape(2, 7) > 1e-8, axis=1)
        saturations += int(np.any(saturation))
        plant.qfrc_applied[:] = 0.
        _, applied, plateau, phase = profile(case, t, nominal)
        torso_rotation = plant.xmat[torso_id].reshape(3, 3)
        expected = applied.copy()
        for i, body in enumerate(body_ids):
            wrist_rotation = plant.xmat[body].reshape(3, 3)
            offset_world = wrist_rotation @ control_model.tip_from_tcp[SIDES[i]][:3, 3]
            point = plant.xpos[body]+offset_world
            force_world, moment_world = torso_rotation @ applied[i, :3], torso_rotation @ applied[i, 3:]
            if local_sensor:
                # Application/evaluation use MuJoCo plant geometry, never
                # Pinocchio poses or the adapter's transformation function.
                mount = np.asarray(case["wrist_from_sensor"][SIDES[i]])
                sensor_rotation = wrist_rotation @ mount[:3, :3]
                sensor_point = plant.xpos[body]+wrist_rotation @ mount[:3, 3]
                if case.get("load_frame") == "sensor":
                    force_world = sensor_rotation @ applied[i, :3]
                    moment_world = sensor_rotation @ applied[i, 3:]
                    point = sensor_point
                expected[i, :3] = sensor_rotation.T @ force_world
                expected[i, 3:] = sensor_rotation.T @ (moment_world-np.cross(sensor_point-point, force_world))
                if case.get("sensor_convention") == "support_delta":
                    expected[i] *= -1.
            mujoco.mj_applyFT(model, plant, force_world, moment_world, point, body, plant.qfrc_applied)
        mujoco.mj_forward(model, plant)
        if penetrating_contacts(model, plant):
            raise RuntimeError("Unexpected contact in "+case["name"])
        if not np.isfinite(q).all() or np.any(q < control_model.lower-1e-6) or np.any(q > control_model.upper+1e-6):
            raise RuntimeError("State validity/limit failure in "+case["name"])
        if step % stride == 0:
            torque = plant.qfrc_actuator[vi].copy()
            clean = JointFeedback(t, q, dq, torque, saturated=tuple(saturation))
            noisy = JointFeedback(t, q+rng.normal(0., .0001, 14), dq+rng.normal(0., .001, 14),
                                  torque+rng.normal(0., .01, 14), saturated=tuple(saturation))
            outputs = [est.update(packet) for est, packet in zip(estimators, (clean, noisy))]
            if (outputs[0] is None) != (outputs[1] is None):
                raise AssertionError("Clean and noisy estimators lost synchronization")
            if outputs[0] is not None:
                out, noisy_out = outputs
                rows.append(dict(time=t, q=q, dq=dq, tau_actuator=torque, expected_wrench_evaluation_only=expected,
                                 applied_wrench_profile_evaluation_only=applied,
                                 estimated=out.wrench, estimated_raw=out.raw_wrench, estimated_noisy=noisy_out.wrench,
                                 valid=out.valid, valid_noisy=noisy_out.valid, scaled_condition=out.scaled_condition,
                                 window_start=out.window_start_s, window_end=out.window_end_s, window_samples=out.window_samples,
                                 plateau=plateau, phase=phase))
        mujoco.mj_step(model, plant)
        mujoco.mj_forward(model, plant)
    arrays = {key: np.array([row[key] for row in rows]) for key in rows[0]}
    np.savez_compressed(folder/(case["name"]+".npz"), **arrays)
    all_mask = arrays["time"] >= .1
    mask = arrays["plateau"] if case["mode"] in ("left", "right", "both") else all_mask
    clean_metrics = arm_metrics(arrays["estimated"], arrays["expected_wrench_evaluation_only"], mask)
    noisy_metrics = arm_metrics(arrays["estimated_noisy"], arrays["expected_wrench_evaluation_only"], mask)
    all_metrics = arm_metrics(arrays["estimated"], arrays["expected_wrench_evaluation_only"], all_mask)
    cross = None
    if case["mode"] in ("left", "right"):
        unloaded = 1 if case["mode"] == "left" else 0
        cross = dict(unloaded_arm=SIDES[unloaded],
                     peak_spurious_force_N=float(np.linalg.norm(arrays["estimated"][:, unloaded, :3], axis=1).max()),
                     peak_spurious_moment_Nm=float(np.linalg.norm(arrays["estimated"][:, unloaded, 3:], axis=1).max()),
                     scope="fixed rigid base; no moving torso or mechanical connector coupling")
    sign_checks = []
    if case["mode"] in ("left", "right", "both"):
        for phase_id in range(12):
            phase_mask = mask & (arrays["phase"] == phase_id)
            for i, side in enumerate(SIDES):
                expected = arrays["expected_wrench_evaluation_only"][phase_mask, i].mean(axis=0)
                axis = int(np.argmax(np.abs(expected)))
                if abs(expected[axis]) > 1e-5:
                    measured = float(arrays["estimated"][phase_mask, i, axis].mean())
                    sign_checks.append(dict(phase=phase_id, arm=side, axis=axis,
                                            expected=float(expected[axis]), measured=measured,
                                            correct=bool(expected[axis]*measured > 0)))
    passed = (all(m["force_rmse_N"] < .15 and m["moment_rmse_Nm"] < .015 for m in clean_metrics.values())
              and np.all(arrays["valid"]) and not saturations and all(s["correct"] for s in sign_checks))
    if cross:
        passed = passed and cross["peak_spurious_force_N"] < .01 and cross["peak_spurious_moment_Nm"] < .001
    result = dict(case=case, success=bool(passed), clean=clean_metrics, noisy=noisy_metrics, all_samples_clean=all_metrics,
                  static_sign_checks=sign_checks, crosstalk=cross, valid_outputs=int(np.count_nonzero(arrays["valid"])),
                  total_arm_outputs=int(arrays["valid"].size), evaluation_samples=int(np.count_nonzero(mask)),
                  output_count=len(rows), mean_output_interval_s=float(np.diff(arrays["time"]).mean()),
                  maximum_scaled_condition=float(arrays["scaled_condition"].max()),
                  wrench_frame=out.frame, convention=out.convention, frame_metadata=out.frame_metadata,
                  torque_saturation_steps=saturations, penetrating_contact_steps=0, runtime_plant_qpos_writes=0,
                  wall_time_s=time.perf_counter()-start)
    write(folder/(case["name"]+"_result.json"), result)
    print("DUAL", json.dumps(dict(name=case["name"], success=result["success"], clean=clean_metrics, noisy=noisy_metrics), ensure_ascii=True), flush=True)
    return result


def plots(folder, results, plot_cases=None, coordinate_label="torso axes at wrist/TCP"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    labels = ("Fx [N]", "Fy [N]", "Fz [N]", "Mx [Nm]", "My [Nm]", "Mz [Nm]")
    plot_cases = plot_cases or (("both_independent", "dual_six_axis_tracking.png"), ("moving_both", "dual_moving_tracking.png"))
    for case_name, filename in plot_cases:
        with np.load(folder/(case_name+".npz")) as data:
            fig, axes = plt.subplots(6, 2, figsize=(13, 12), constrained_layout=True)
            for i, side in enumerate(SIDES):
                for k in range(6):
                    ax = axes[k, i]
                    ax.plot(data["time"], data["expected_wrench_evaluation_only"][:, i, k], "k--", lw=1.5, label="Applied (evaluation)")
                    ax.plot(data["time"], data["estimated"][:, i, k], color="#286aa7", lw=1, label="Streaming estimate")
                    ax.plot(data["time"], data["estimated_noisy"][:, i, k], color="#d29a34", lw=.7, alpha=.65, label="With sensor noise")
                    ax.set_ylabel(labels[k]); ax.set_xlabel("Time [s]"); ax.grid(alpha=.2)
                    if k == 0:
                        ax.set_title(side+" arm"); ax.legend(fontsize=7)
            fig.suptitle("Dual-arm six-axis wrench | "+case_name+"\n"+coordinate_label+"; joint telemetry only", fontsize=13)
            fig.savefig(folder/filename, dpi=140); plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    x = np.arange(len(results)); names = [r["case"]["name"] for r in results]
    for i, side in enumerate(SIDES):
        axes[0].bar(x+(.18 if i else -.18), [r["clean"][side]["force_rmse_N"] for r in results], width=.36, label=side)
        axes[1].bar(x+(.18 if i else -.18), [r["noisy"][side]["force_rmse_N"] for r in results], width=.36, label=side)
    for ax, title in zip(axes, ("Clean joint telemetry", "Synthetic noisy telemetry")):
        ax.set_title(title); ax.set_ylabel("Force error RMSE [N]"); ax.set_xticks(x, names, rotation=45, ha="right")
        ax.grid(axis="y", alpha=.2); ax.legend()
    fig.suptitle(f"Streaming dual-arm wrench estimation: {len(results)} predeclared development cases")
    fig.savefig(folder/"benchmark_summary.png", dpi=150); plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"reports/dual_wrench_streaming")
    args = parser.parse_args()
    folder = args.output.resolve(); folder.mkdir(parents=True, exist_ok=True)
    if (folder/"protocol.json").exists():
        raise FileExistsError("Existing trials are preserved; use a new --output directory")
    model, arms, metadata = build_scene(folder)
    protocol = dict(cases=CASES, pinocchio_version=pin.__version__, mujoco_version=mujoco.__version__,
                    thresholds=dict(clean_force_rmse_N=.15, clean_moment_rmse_Nm=.015,
                                    unloaded_arm_peak_force_N=.01, unloaded_arm_peak_moment_Nm=.001),
                    model=metadata, control="joint impedance with Pinocchio gravity only, 50Hz commands, 1kHz inner loop",
                    sensor_noise_std=dict(q_rad=.0001, dq_rad_s=.001, torque_Nm=.01), noise_seed_base=2026102917,
                    evaluation="static pulses: local time .40.. .65s; moving: all outputs after .1s; full-time errors also saved",
                    algorithm="causal timestamped torque integration matched to velocity difference; 10Hz output LPF",
                    components=["Fx", "Fy", "Fz", "Mx", "My", "Mz"], frame="torso axes at wrist or explicit synthetic TCP",
                    leakage_boundary="streaming API accepts q,dq,tau,timestamps only; no acceleration or applied load",
                    limitations=["fixed base/waist/legs", "same source URDF across independent engines",
                                 "synthetic matched motor inertia/damping", "no real OmniPicker calibration",
                                 "independent forces, not a physical plug/socket contact test",
                                 "noise robustness is diagnostic; clean metrics define the pass criteria"], robot_commands_sent=False)
    protocol["model"]["servo"] = protocol["control"]
    write(folder/"protocol.json", protocol)
    results = [run_case(model, arms, case, folder, 2026102917+i) for i, case in enumerate(CASES)]
    summary = dict(success=all(r["success"] for r in results), results=results,
                   total_simulation_time_s=sum(c["duration"] for c in CASES),
                   correct_static_sign_checks=sum(x["correct"] for r in results for x in r["static_sign_checks"]),
                   total_static_sign_checks=sum(len(r["static_sign_checks"]) for r in results),
                   robot_commands_sent=False, limitations=protocol["limitations"])
    write(folder/"summary.json", summary); plots(folder, results)
    sources = [Path(__file__), ROOT/"x2_kinematics/dual_wrench.py", ROOT/"x2_kinematics/wrench.py", ROOT/"x2_kinematics/pinocchio_backend.py"]
    write(folder/"source_hashes.json", {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    print("SUMMARY", json.dumps(dict(success=summary["success"], output=str(folder)), ensure_ascii=True), flush=True)
    return 0 if summary["success"] else 2


if __name__ == "__main__":
    sys.exit(main())
