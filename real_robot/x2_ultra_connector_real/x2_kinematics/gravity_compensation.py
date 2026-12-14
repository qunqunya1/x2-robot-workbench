"""Gravity feedforward command builder for joint impedance control.

This module calculates proposals only; no robot transport is implemented.
"""
from dataclasses import dataclass
import numpy as np

from .pinocchio_backend import PinocchioDynamics, arm_vector
from .wrench import impedance_torque


@dataclass(frozen=True)
class GravityCommand:
    q_target_rad: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    torque_extra_Nm: np.ndarray
    predicted_total_torque_Nm: np.ndarray
    within_urdf_limits: bool
    predicted_torque_saturated: bool

    def as_dict(self):
        return {"q_target_rad": self.q_target_rad.tolist(), "kp": self.kp.tolist(), "kd": self.kd.tolist(),
                "torque_extra_Nm": self.torque_extra_Nm.tolist(),
                "predicted_total_torque_Nm": self.predicted_total_torque_Nm.tolist(),
                "within_urdf_limits": self.within_urdf_limits,
                "predicted_torque_saturated": self.predicted_torque_saturated,
                "execution_enabled": False}


class GravityCompensator:
    def __init__(self, dynamics=None):
        self.dynamics = dynamics or PinocchioDynamics()

    def compute(self, q_current, scale=1.):
        if not np.isfinite(scale) or not 0 <= scale <= 1:
            raise ValueError("Gravity feedforward scale must be between 0 and 1")
        return scale*self.dynamics.gravity(arm_vector(q_current, "q_current"))

    def command(self, q_current, dq_current, q_target, kp, kd, scale=1.):
        q = arm_vector(q_current, "q_current")
        dq = arm_vector(dq_current, "dq_current")
        target = arm_vector(q_target, "q_target")
        p, d = arm_vector(kp, "kp"), arm_vector(kd, "kd")
        extra = self.compute(q, scale)
        total = np.concatenate([impedance_torque(q[s], dq[s], target[s], p[s], d[s], extra[s])
                                for s in (slice(0, 7), slice(7, 14))])
        within = bool(np.all(q >= self.dynamics.lower) and np.all(q <= self.dynamics.upper)
                      and np.all(target >= self.dynamics.lower) and np.all(target <= self.dynamics.upper))
        saturated = bool(np.any(np.abs(total) > self.dynamics.effort_limits))
        # Do not silently clip gravity alone: limits apply to PD+feedforward.
        return GravityCommand(target, p, d, extra, total, within, saturated)
