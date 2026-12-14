"""Test endpoint wrench estimation with q_des/Kp/Kd/tau_extra impedance.

No Pinocchio install is needed for this backend-independent first validation.
MuJoCo supplies model terms from measured state in an isolated scratch data
object. Applied Cartesian loads are visible ONLY to the plant and evaluator.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

from .core import ArmKinematics
from .simulate import ROOT, SIDES, DT, KP, KD, build_scene, initialise, penetrating_contacts, write
from .wrench import AccelerationFromVelocity, LowPass, estimate_wrench, external_joint_residual, impedance_torque, window_model_torque

SAMPLE_DT = .005
COMMAND_DT = .02
METHODS = ("window_feedback", "window_reconstructed", "dynamic_feedback", "quasi_static_feedback", "noisy_window_feedback",
           "reconstruction_kp_plus10pct", "oracle_sim_acceleration")
CASES = (("hold_six_axes_both_signs", 15.4), ("moving_no_external", 5.), ("moving_mixed_wrench", 5.))


class StateOnlyDynamics:
    """Model computation from q,dq only; no plant ctrl/load/acceleration access."""
    def __init__(self, model, qidx, vidx):
        self.model = model
        self.qidx, self.vidx = qidx, vidx
        self.data = mujoco.MjData(model)
        self.gravity_data = mujoco.MjData(model)
        self.mass = np.zeros((model.nv, model.nv))

    def gravity(self, q):
        d = self.gravity_data
        d.qpos[self.qidx] = q
        d.qvel[:] = 0
        mujoco.mj_forward(self.model, d)
        return d.qfrc_bias[self.vidx].copy()

    def terms(self, q, dq):
        d = self.data
        d.qpos[self.qidx], d.qvel[self.vidx] = q, dq
        mujoco.mj_forward(self.model, d)
        mujoco.mj_fullM(self.model, d, self.mass)
        return (self.mass[np.ix_(self.vidx, self.vidx)].copy(),
                d.qfrc_bias[self.vidx].copy()-d.qfrc_passive[self.vidx].copy())


def smooth(u):
    u = np.clip(u, 0., 1.)
    return 10*u**3-15*u**4+6*u**5


def test_signal(case, t, nominal):
    """Predefined load profiles. Never passed into the estimator functions."""
    target = nominal.copy()
    wrench = np.zeros((2, 6))
    plateau = False
    phase = -1
    if case == "hold_six_axes_both_signs":
        elapsed = t-.5
        if 0 <= elapsed < 14.4:
            phase = min(11, int(elapsed/1.2))
            u = elapsed-phase*1.2
            axis = phase//2
            sign = 1. if phase % 2 == 0 else -1.
            amplitude = 2. if axis < 3 else .08
            envelope = float(smooth(u/.15)) if u < .15 else (1. if u < .75 else float(1-smooth((u-.75)/.15)))
            wrench[0, axis] = sign*amplitude*envelope
            wrench[1, axis] = -sign*amplitude*envelope
            plateau = .4 <= u <= .7
    else:
        s = float(smooth((t-.5)/4.))
        movement = np.sin(2*np.pi*s)
        target += np.tile([.05, .03, -.04, .04, .03, .015, -.02], 2)*movement
        if case == "moving_mixed_wrench":
            envelope = np.sin(np.pi*s)**2
            wrench = np.array([[1.2, -.8, .6, .04, -.03, .05], [-.7, .9, -1., -.05, .02, -.04]])*envelope
    return target, wrench, plateau, phase


def metrics(estimate, truth, mask):
    e = estimate[mask]-truth[mask]
    force = np.linalg.norm(e[:, :, :3], axis=2)
    moment = np.linalg.norm(e[:, :, 3:], axis=2)
    return dict(samples=int(np.count_nonzero(mask)), force_rmse_N=float(np.sqrt(np.mean(force**2))),
                moment_rmse_Nm=float(np.sqrt(np.mean(moment**2))),
                maximum_force_error_N=float(force.max()), maximum_moment_error_Nm=float(moment.max()))


def run_case(model, arms, name, duration, folder, config, backend_factory=None):
    plant, qidx, vidx = initialise(model, arms)
    if penetrating_contacts(model, plant):
        raise RuntimeError("Initial robot collision")
    body_ids = [model.body(side+"_wrist_roll_link").id for side in SIDES]
    torso = model.body("torso_link").id
    backend = StateOnlyDynamics(model, qidx, vidx) if backend_factory is None else backend_factory()
    oracle_backend = backend if backend_factory is None else StateOnlyDynamics(model, qidx, vidx)
    nominal = plant.qpos[qidx].copy()
    desired, extra = nominal.copy(), backend.gravity(nominal)
    acceleration = [AccelerationFromVelocity(config["acceleration_lpf_hz"]) for _ in SIDES]
    noisy_acceleration = [AccelerationFromVelocity(config["acceleration_lpf_hz"]) for _ in SIDES]
    filters = {method: [LowPass(config["wrench_lpf_hz"]) for _ in SIDES] for method in METHODS if method != "oracle_sim_acceleration"}
    rng = np.random.default_rng(config["noise_seed"])
    records = []
    total_steps = round(duration/DT)
    saturations = collisions = 0
    invalid = {method: 0 for method in METHODS}
    reconstruction_difference = 0.
    actuator_integral = np.zeros(14)
    request_integral = np.zeros(14)
    wrong_request_integral = np.zeros(14)
    window_steps = 0
    previous = None
    start = time.perf_counter()
    for step in range(total_steps):
        t = step*DT
        q, dq = plant.qpos[qidx].copy(), plant.qvel[vidx].copy()
        if step % round(COMMAND_DT/DT) == 0:
            desired = test_signal(name, t, nominal)[0]
            extra = backend.gravity(q)
        requested = np.concatenate([impedance_torque(q[i*7:(i+1)*7], dq[i*7:(i+1)*7], desired[i*7:(i+1)*7],
                                              KP[i*7:(i+1)*7], KD[i*7:(i+1)*7], extra[i*7:(i+1)*7]) for i in range(2)])
        plant.ctrl[:] = np.clip(requested, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])
        saturated = bool(np.any(np.abs(requested-plant.ctrl) > 1e-8))
        saturations += int(saturated)
        plant.qfrc_applied[:] = 0
        _, applied, plateau, phase = test_signal(name, t, nominal)
        rotation = plant.xmat[torso].reshape(3, 3)
        for i, body in enumerate(body_ids):
            # Independent MuJoCo endpoint-force application. Not J.T from our
            # estimator, and never handed to the sensor processing path.
            mujoco.mj_applyFT(model, plant, rotation @ applied[i, :3], rotation @ applied[i, 3:],
                              plant.xpos[body].copy(), body, plant.qfrc_applied)
        mujoco.mj_forward(model, plant)
        actuator_torque_now = plant.qfrc_actuator[vidx].copy()
        wrong_request_now = requested+.1*KP*(desired-q)
        contacts = penetrating_contacts(model, plant)
        if contacts:
            collisions += 1
            raise RuntimeError("Unexpected robot collision: "+json.dumps(contacts))
        if np.any(q < np.r_[arms["left"].lower, arms["right"].lower]-1e-6) or np.any(q > np.r_[arms["left"].upper, arms["right"].upper]+1e-6):
            raise RuntimeError("Joint limit exceeded")
        if step % round(SAMPLE_DT/DT) == 0:
            actual_torque = plant.qfrc_actuator[vidx].copy()
            reconstruction_difference = max(reconstruction_difference, float(np.max(np.abs(actual_torque-requested))))
            mass, bias_minus_passive = backend.terms(q, dq)
            gravity = backend.gravity(q)
            ddq = np.concatenate([acceleration[i].update(dq[i*7:(i+1)*7], t)[0] for i in range(2)])
            # These synthetic sensor noises are explicit robustness tests.
            nq = q+rng.normal(0., config["noise_q_std_rad"], 14)
            nv = dq+rng.normal(0., config["noise_dq_std_rad_s"], 14)
            nt = actual_torque+rng.normal(0., config["noise_tau_std_Nm"], 14)
            na = np.concatenate([noisy_acceleration[i].update(nv[i*7:(i+1)*7], t)[0] for i in range(2)])
            noisy_mass, noisy_bias = backend.terms(nq, nv)
            required = mass @ ddq+bias_minus_passive
            if previous is None:
                window_required = required.copy()
                noisy_required = noisy_mass @ na+noisy_bias
                torque_mean, request_mean, wrong_mean = actual_torque, requested, wrong_request_now
            else:
                old_mass, old_bias, old_dq, old_noisy_mass, old_noisy_bias, old_nv = previous
                window_required = np.concatenate([window_model_torque(old_mass[s, s], mass[s, s], old_bias[s], bias_minus_passive[s], old_dq[s], dq[s], SAMPLE_DT)
                                                  for s in (slice(0, 7), slice(7, 14))])
                noisy_required = np.concatenate([window_model_torque(old_noisy_mass[s, s], noisy_mass[s, s], old_noisy_bias[s], noisy_bias[s], old_nv[s], nv[s], SAMPLE_DT)
                                                 for s in (slice(0, 7), slice(7, 14))])
                torque_mean = actuator_integral/(window_steps*DT)
                request_mean = request_integral/(window_steps*DT)
                wrong_mean = wrong_request_integral/(window_steps*DT)
            noisy_torque_mean = torque_mean+rng.normal(0., config["noise_tau_std_Nm"]/np.sqrt(max(1, window_steps)), 14)
            # Oracle is explicitly diagnostic only. Deployment paths above
            # derive acceleration exclusively from sampled joint velocity.
            if backend_factory is None:
                oracle_required = mass @ plant.qacc[vidx]+bias_minus_passive
            else:
                oracle_mass, oracle_bias = oracle_backend.terms(q, dq)
                oracle_required = oracle_mass @ plant.qacc[vidx]+oracle_bias
            estimates = np.zeros((len(METHODS), 2, 6))
            quality = np.zeros((len(METHODS), 2), dtype=bool)
            conditions = np.zeros(2)
            for i, side in enumerate(SIDES):
                s = slice(i*7, (i+1)*7)
                j = arms[side].jacobian(q[s]) if backend_factory is None else backend.jacobian(q, side)
                noisy_j = arms[side].jacobian(nq[s]) if backend_factory is None else backend.jacobian(nq, side)
                residuals = (external_joint_residual(window_required[s], torque_mean[s]),
                             external_joint_residual(window_required[s], request_mean[s]),
                             external_joint_residual(required[s], actual_torque[s]),
                             external_joint_residual(gravity[s], actual_torque[s]),
                             external_joint_residual(noisy_required[s], noisy_torque_mean[s]),
                             external_joint_residual(window_required[s], wrong_mean[s]),
                             external_joint_residual(oracle_required[s], actual_torque[s]))
                for m, method in enumerate(METHODS):
                    result = estimate_wrench(noisy_j if method == "noisy_window_feedback" else j, residuals[m],
                                             torque_source="reconstructed" if method in ("window_reconstructed", "reconstruction_kp_plus10pct") else "measured",
                                             damping_m=config["damping_m"], max_condition=config["max_scaled_condition"],
                                             torque_saturated=saturated)
                    estimates[m, i] = result.wrench if method == "oracle_sim_acceleration" else filters[method][i].update(result.wrench, SAMPLE_DT)
                    quality[m, i] = result.valid
                    invalid[method] += int(not result.valid)
                    conditions[i] = result.scaled_condition
            records.append(dict(time=t, q=q, dq=dq, q_target=desired.copy(), torque_extra=extra.copy(),
                                tau_actuator=actual_torque, tau_request=requested, ddq_causal=ddq,
                                tau_interval_mean=torque_mean.copy(), tau_request_interval_mean=request_mean.copy(),
                                model_interval_required=window_required.copy(),
                                expected_wrench_evaluation_only=applied, estimates=estimates, valid=quality,
                                scaled_conditions=conditions, plateau=plateau, pulse_phase=phase))
            previous = (mass.copy(), bias_minus_passive.copy(), dq.copy(), noisy_mass.copy(), noisy_bias.copy(), nv.copy())
            actuator_integral[:] = 0.; request_integral[:] = 0.; wrong_request_integral[:] = 0.; window_steps = 0
        actuator_integral += actuator_torque_now*DT
        request_integral += requested*DT
        wrong_request_integral += wrong_request_now*DT
        window_steps += 1
        mujoco.mj_step(model, plant)
        # Refresh placements at the integrated state, before the next load is
        # applied at its moving application point.
        mujoco.mj_forward(model, plant)
        if step % 2000 == 0:
            print(f"PROGRESS {name}: {t:.1f}/{duration:.1f}s", flush=True)
    arrays = {key: np.array([row[key] for row in records]) for key in records[0]}
    np.savez_compressed(folder/(name+".npz"), **arrays)
    all_mask = arrays["time"] >= .1
    stationary = arrays["plateau"] if name == "hold_six_axes_both_signs" else all_mask
    results = {}
    for m, method in enumerate(METHODS):
        results[method] = dict(all_samples=metrics(arrays["estimates"][:, m], arrays["expected_wrench_evaluation_only"], all_mask),
                               evaluation_window=metrics(arrays["estimates"][:, m], arrays["expected_wrench_evaluation_only"], stationary),
                               invalid_arm_samples=invalid[method])
    main = results["window_feedback"]["evaluation_window"]
    oracle = results["oracle_sim_acceleration"]["all_samples"]
    passed = (main["force_rmse_N"] < config["force_rmse_limit_N"] and main["moment_rmse_Nm"] < config["moment_rmse_limit_Nm"]
              and oracle["force_rmse_N"] < 1e-5 and oracle["moment_rmse_Nm"] < 1e-6 and not saturations and not collisions
              and invalid["window_feedback"] == 0)
    report = dict(case=name, success=bool(passed), duration_s=duration, samples=len(records),
                  methods=results, evaluation="predefined plateau windows" if name == "hold_six_axes_both_signs" else "all samples after first 0.1s",
                  maximum_scaled_condition=float(arrays["scaled_conditions"].max()),
                  torque_saturation_steps=saturations, penetrating_contact_steps=collisions,
                  ideal_pd_reconstruction_vs_actual_max_Nm=reconstruction_difference,
                  estimator_backend="MuJoCo" if backend_factory is None else type(backend).__name__,
                  wall_time_s=time.perf_counter()-start, runtime_plant_qpos_writes=0)
    write(folder/(name+"_result.json"), report)
    print("RESULT", name, json.dumps(dict(success=report["success"], main=main), ensure_ascii=True), flush=True)
    return report


def plots(folder):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    labels = ("Fx [N]", "Fy [N]", "Fz [N]", "Mx [Nm]", "My [Nm]", "Mz [Nm]")
    figure, axes = plt.subplots(6, 2, figsize=(13, 13), constrained_layout=True)
    with np.load(folder/"hold_six_axes_both_signs.npz") as data:
        for axis in range(6):
            for arm, side in enumerate(SIDES):
                a = axes[axis, arm]
                a.plot(data["time"], data["expected_wrench_evaluation_only"][:, arm, axis], "k--", lw=1.5, label="Applied (evaluation)")
                for method, color in (("window_feedback", "#2368aa"), ("noisy_window_feedback", "#d99426")):
                    a.plot(data["time"], data["estimates"][:, METHODS.index(method), arm, axis], color=color, lw=.9, label=method)
                a.set_ylabel(labels[axis]); a.set_xlabel("Time [s]"); a.grid(alpha=.2)
                if axis == 0:
                    a.set_title(side+" arm"); a.legend(fontsize=7)
    figure.suptitle("Six-axis wrench recovery | joint impedance + gravity feedforward\nKnown +/- loads at each wrist; estimator receives only joint-state/torque data", fontsize=13)
    figure.savefig(folder/"six_axis_estimation.png", dpi=140)
    plt.close(figure)
    figure, axes = plt.subplots(6, 2, figsize=(13, 13), constrained_layout=True)
    for col, name in enumerate(("moving_no_external", "moving_mixed_wrench")):
        with np.load(folder/(name+".npz")) as data:
            for axis in range(6):
                a = axes[axis, col]
                a.plot(data["time"], data["expected_wrench_evaluation_only"][:, 0, axis], "k--", lw=1.5, label="Applied (evaluation)")
                for method, color in (("window_feedback", "#2368aa"), ("quasi_static_feedback", "#bf5048"), ("noisy_window_feedback", "#d99426")):
                    a.plot(data["time"], data["estimates"][:, METHODS.index(method), 0, axis], color=color, lw=1., label=method)
                a.set_ylabel(labels[axis]); a.set_xlabel("Time [s]"); a.grid(alpha=.2)
                if axis == 0:
                    a.set_title(name+" | left arm"); a.legend(fontsize=6)
    figure.suptitle("Motion test: synchronized-window residual vs gravity-only residual\n1 kHz torque window / 200 Hz estimation, trailing 5 ms windows, 10 Hz output filter", fontsize=13)
    figure.savefig(folder/"motion_comparison.png", dpi=140)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"reports/wrench_impedance_simulation")
    args = parser.parse_args()
    folder = args.output.resolve(); folder.mkdir(parents=True, exist_ok=True)
    if (folder/"protocol.json").exists():
        raise FileExistsError("Preserve existing trials; specify a new --output directory")
    model, arms, model_info = build_scene(folder)
    config = dict(sample_interval_s=SAMPLE_DT, command_interval_s=COMMAND_DT,
                  actuator_torque_window_sampling_interval_s=DT,
                  acceleration_lpf_hz=20., wrench_lpf_hz=10., damping_m=.0001,
                  characteristic_length_m=.1, max_scaled_condition=100.,
                  noise_seed=2026102907, noise_q_std_rad=.0001, noise_dq_std_rad_s=.001, noise_tau_std_Nm=.01,
                  force_rmse_limit_N=.15, moment_rmse_limit_Nm=.015)
    protocol = dict(cases=[dict(name=name, duration_s=duration) for name, duration in CASES],
                    control="tau=Kp*(q_des-q)-Kd*dq+gravity(q_sampled); no commanded velocity; extra torque held at 50Hz",
                    user_interface="joint position + individual kp/kd + extra torque; firmware inner-loop implementation unverified",
                    gravity_compensation_only=True, simulation_dt_s=DT, model=model_info, config=config,
                    methods=list(METHODS), reference_wrench="environment on robot, wrist origin, torso axes, [Fx,Fy,Fz,Mx,My,Mz]",
                    static_profile="12 signed pulses: +/- each force axis at 2N, +/- each moment axis at 0.08Nm; right arm opposite sign",
                    static_metric_window="pulse local time 0.40..0.70s; ramps/transients retained and reported separately",
                    main_estimator="window_feedback: mean actuator torque over past 5ms, velocity difference over same window, trapezoid model terms; timestamp is end of trailing window",
                    revision="Preserves failed initial instantaneous-torque/filtered-acceleration method as dynamic_feedback. New window method additionally uses 1kHz torque averages; not a same-input-rate algorithm-only comparison.",
                    leakage_boundary="Only oracle_sim_acceleration uses simulator qacc; applied loads never enter deployable estimators",
                    limitations=["matched plant and dynamics model", "synthetic Gaussian sensor noise, synchronized samples",
                                 "no actual motor current/torque sensor model or firmware filters", "no calibrated OmniPicker/tool load"],
                    robot_commands_sent=False)
    # Override inherited Cartesian-demo metadata with this experiment's actual servo.
    protocol["model"]["servo"] = protocol["control"]
    write(folder/"protocol.json", protocol)
    results = [run_case(model, arms, name, duration, folder, config) for name, duration in CASES]
    summary = dict(success=all(row["success"] for row in results), results=results, robot_commands_sent=False,
                   actual_torque_channel="MuJoCo actuator generalized force, ideal simulator feedback",
                   reconstructed_torque_channel="known ideal impedance law; not independent measured torque",
                   pinocchio_installed_or_used=False,
                   limitations=protocol["limitations"])
    write(folder/"summary.json", summary)
    plots(folder)
    sources = [Path(__file__), ROOT/"x2_kinematics/wrench.py", ROOT/"x2_kinematics/core.py"]
    write(folder/"source_hashes.json", {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    print("SUMMARY", json.dumps(dict(success=summary["success"], output=str(folder)), ensure_ascii=True), flush=True)
    return 0 if summary["success"] else 2


if __name__ == "__main__":
    sys.exit(main())
