"""Supplied initialization and validation; student algorithms live beside this file."""

import math

import numpy as np


def pseudoinverse(J, damping):
    """Return the damped pseudoinverse (n x m) of an m x n Jacobian.

    Multiply the returned matrix by the requested Cartesian velocity to obtain
    joint velocities. Positive damping regularizes the Moore-Penrose inverse.
    """
    J = np.asarray(J, dtype=float)
    if J.ndim != 2 or 0 in J.shape or not np.all(np.isfinite(J)):
        raise ValueError("The Jacobian must be a nonempty finite matrix.")
    if not math.isfinite(damping) or damping <= 0:
        raise ValueError("Damping must be finite and positive.")
    A = J @ J.T + damping**2 * np.eye(J.shape[0])
    return np.linalg.solve(A, J).T


class PlanarArm:
    """Link lengths shared by the student and reference planar-arm models."""

    def __init__(self, l1=None, l2=None):
        from . import kinematics

        l1 = kinematics.L1 if l1 is None else l1
        l2 = kinematics.L2 if l2 is None else l2
        if not all(math.isfinite(x) and x > 0 for x in (l1, l2)):
            raise ValueError("Link lengths must be finite and positive.")
        self.l1, self.l2 = l1, l2


class ArmController:
    """Model and control settings, without supplying the student's velocity law."""

    def __init__(self, model, *, gain=None, damping=None, max_speed=None):
        from . import control

        gain = control.GAIN if gain is None else gain
        damping = control.DAMPING if damping is None else damping
        max_speed = control.MAX_SPEED if max_speed is None else max_speed
        if not all(math.isfinite(x) and x > 0 for x in (gain, damping, max_speed)):
            raise ValueError("Gain, damping and speed limit must be positive.")
        self.model = model
        self.gain, self.damping, self.max_speed = gain, damping, max_speed
