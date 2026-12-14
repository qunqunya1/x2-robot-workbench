"""Cross-check actual Pinocchio installation against MuJoCo and analytic FK."""
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
import pinocchio as pin

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from x2_kinematics.core import ArmKinematics
from x2_kinematics.pinocchio_backend import PinocchioDynamics
from x2_kinematics.gravity_compensation import GravityCompensator
from x2_kinematics.simulate import build_scene, initialise
from x2_kinematics.simulate_wrench import StateOnlyDynamics


def validate(folder):
    folder.mkdir(parents=True, exist_ok=True)
    model, arms, _ = build_scene(folder)
    _, qi, vi = initialise(model, arms)
    reference = StateOnlyDynamics(model, qi, vi)
    candidate = PinocchioDynamics(rotor_inertia=.005, viscous_damping=.03)
    rng = np.random.default_rng(2026102911)
    maxima = dict(gravity_Nm=0., mass_matrix_kg_m2=0., nonlinear_Nm=0.,
                  fk_matrix=0., jacobian=0., rnea_identity_Nm=0.)
    for _ in range(48):
        q = candidate.lower+rng.uniform(.2, .8, 14)*(candidate.upper-candidate.lower)
        v, a = rng.uniform(-.1, .1, 14), rng.uniform(-.2, .2, 14)
        mc, bc = candidate.terms(q, v)
        mr, br = reference.terms(q, v)
        values = dict(gravity_Nm=np.max(np.abs(candidate.gravity(q)-reference.gravity(q))),
                      mass_matrix_kg_m2=np.max(np.abs(mc-mr)), nonlinear_Nm=np.max(np.abs(bc-br)),
                      rnea_identity_Nm=np.max(np.abs(candidate.inverse_dynamics(q, v, a)-(mc @ a+bc))))
        for i, side in enumerate(("left", "right")):
            values["fk_matrix"] = max(values.get("fk_matrix", 0.), np.max(np.abs(candidate.pose(q, side)-arms[side].fk(q[i*7:(i+1)*7]))))
            values["jacobian"] = max(values.get("jacobian", 0.), np.max(np.abs(candidate.jacobian(q, side)-arms[side].jacobian(q[i*7:(i+1)*7]))))
        for name, value in values.items():
            maxima[name] = max(maxima[name], float(value))
    tilted = PinocchioDynamics(waist_reference_rad=(.2, -.12, .15))
    q = .5*(tilted.lower+tilted.upper)
    q_model = tilted._q(q)
    numeric = np.zeros(14)
    step = 1e-6
    for i, index in enumerate(tilted.q_indices):
        plus, minus = q_model.copy(), q_model.copy()
        plus[index] += step; minus[index] -= step
        numeric[i] = (pin.computePotentialEnergy(tilted.model, tilted.data, plus)
                      -pin.computePotentialEnergy(tilted.model, tilted.data, minus))/(2*step)
    potential_error = float(np.max(np.abs(numeric-tilted.gravity(q))))
    command = GravityCompensator(candidate).command(q, np.zeros(14), q, np.ones(14)*20, np.ones(14))
    np.testing.assert_allclose(command.torque_extra_Nm, candidate.gravity(q), atol=1e-12, rtol=0)
    if command.predicted_torque_saturated or not command.within_urdf_limits:
        raise AssertionError("Unexpected invalid gravity command")
    thresholds = dict(gravity_Nm=.001, mass_matrix_kg_m2=1e-5, nonlinear_Nm=.001,
                      fk_matrix=1e-10, jacobian=1e-10, rnea_identity_Nm=1e-10)
    success = all(maxima[k] < limit for k, limit in thresholds.items()) and potential_error < 1e-6
    report = dict(success=success, pinocchio_version=pin.__version__, mujoco_version=mujoco.__version__,
                  independent_configurations=48, maximum_absolute_differences=maxima, thresholds=thresholds,
                  tilted_waist_potential_gradient_gravity_max_error_Nm=potential_error,
                  gravity_command=command.as_dict(), backend=candidate.metadata(), robot_commands_sent=False)
    (folder/"validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return report


if __name__ == "__main__":
    report = validate(ROOT/"reports/pinocchio_validation")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    sys.exit(0 if report["success"] else 2)
