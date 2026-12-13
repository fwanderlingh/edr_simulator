"""Planar-arm exercises embedded in the shared desktop activity lifecycle.

The student model is evaluated only when Start/Step is used. Merely selecting
an unfinished exercise therefore leaves the scene available for inspection.
"""

import math

import numpy as np

from robotics_sim import Pose, Velocity
from . import control, kinematics
from .control import StudentArmController
from .kinematics import StudentPlanarArm
from robotics_sim.sim.references.planar_arm import ReferenceArmController, ReferencePlanarArm
from robotics_sim.geometry.transforms import transform_point


def finite_vector(value, size, name):
    value = np.asarray(value, dtype=float)
    if value.shape != (size,) or not np.all(np.isfinite(value)):
        raise ValueError(f"{name} must contain {size} finite values.")
    return value


class ArmBase:
    """Fixed mounting frame used by the session's common pose/stop interfaces."""

    def __init__(self, world, *, height=0.2):
        self.world = world
        self.height = height
        self.body_id = world.add_cylinder(Pose(z=height / 2), radius=0.09, height=height,
                                          color=(0.16, 0.34, 0.31, 1))
        self.command = Velocity()

    def pose(self):
        return Pose(z=self.height)

    def set_velocity(self, vx=0.0, vy=0.0, omega=0.0, *, frame="body"):
        if vx or vy or omega:
            raise ValueError("The arm exercise has a fixed base.")
        self.command = Velocity(frame=frame)

    def apply_command(self):
        pass


class ArmActivity:
    """Forward kinematics and endpoint-control exercises for a fixed 2R arm.

    ``step`` advances only the kinematic activity; ActivitySession owns the
    shared physics clock and calls ``world.physics.step`` exactly once.
    """

    tasks = ("arm_forward", "arm_control")
    extra_columns = ("q1_rad", "q2_rad", "tip_x_m", "tip_y_m", "target_x_m",
                     "target_y_m", "residual_m", "q1_dot_rad_s", "q2_dot_rad_s",
                     "model_error_m", "outcome")
    height = 0.2

    def __init__(self, world, task, model="reference", *, initial=None,
                 target=None, gain=None, damping=None, max_speed=None, eps_pos=None):
        if task not in self.tasks:
            raise ValueError("Choose a forward-kinematics or control arm activity.")
        if model not in ("reference", "student"):
            raise ValueError("Choose model reference or student.")
        initial = kinematics.DEFAULT_INITIAL if initial is None else initial
        target = kinematics.DEFAULT_TARGET if target is None else target
        self.eps_pos = control.EPS_POS if eps_pos is None else eps_pos
        if not math.isfinite(self.eps_pos) or self.eps_pos <= 0:
            raise ValueError("Arrival tolerance must be finite and positive.")
        self.world, self.task, self.model_name = world, task, model
        self.q = finite_vector(initial, 2, "Initial joint configuration").copy()
        if np.any(np.abs(self.q) > math.pi):
            raise ValueError("Initial joints must be within [-pi, pi].")
        self.target_xy = finite_vector(target, 2, "Target").copy()
        geometry = dict(l1=kinematics.L1, l2=kinematics.L2)
        self.plant = ReferencePlanarArm(**geometry)
        self.model = (StudentPlanarArm if model == "student" else ReferencePlanarArm)(**geometry)
        controller = StudentArmController if model == "student" else ReferenceArmController
        self.controller = controller(self.model,
            gain=control.GAIN if gain is None else gain,
            damping=control.DAMPING if damping is None else damping,
            max_speed=control.MAX_SPEED if max_speed is None else max_speed)
        self.robot = ArmBase(world, height=self.height)
        self.dq = np.zeros(2)
        self.time = 0.0
        self.outcome = "RUNNING"
        self.evaluated = False
        self.model_error = None
        self.predictions = ()

    @property
    def done(self):
        return self.outcome != "RUNNING"

    @property
    def target(self):
        return (*self.target_xy, self.height)

    def chain(self, q):
        """Independent plant geometry, never the student's forward result."""
        q1, _ = q
        local = (np.zeros(3),
                 self.plant.l1 * np.array([math.cos(q1), math.sin(q1), 0]),
                 self.plant.forward_pose(q)[:3, 3])
        T_w_0 = self.robot.pose().matrix()
        return np.array([transform_point(T_w_0, point) for point in local])

    @property
    def points(self):
        return self.chain(self.q)

    @property
    def residual(self):
        return float(np.linalg.norm(self.target_xy - self.plant.forward(self.q)))

    @property
    def extra_values(self):
        tip = self.plant.forward(self.q)
        return (*self.q, *tip, *self.target_xy, self.residual, *self.dq,
                "" if self.model_error is None else self.model_error, self.outcome)

    @property
    def readout(self):
        tip = self.plant.forward(self.q)
        lines = [f"q1 / q2: {self.q[0]:.3f} / {self.q[1]:.3f} rad",
                 f"Tip: ({tip[0]:.3f}, {tip[1]:.3f}) m",
                 f"Target: ({self.target_xy[0]:.3f}, {self.target_xy[1]:.3f}) m"]
        if not self.evaluated:
            lines.append("Press Start or Step to evaluate the selected model.")
        elif self.task == "arm_forward":
            lines.append(f"Forward error: {self.model_error:.6f} m | {self.outcome}")
        else:
            lines.append(f"Residual: {self.residual:.6f} m | {self.outcome}")
            lines.append(f"Joint speeds: {self.dq[0]:.3f} / {self.dq[1]:.3f} rad/s")
        return "\n".join(lines)

    def stop(self):
        self.dq = np.zeros(2)
        self.robot.set_velocity()

    def timeout(self):
        if not self.done:
            self.outcome = "TIMEOUT"
        self.stop()

    def step(self, dt):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("The activity timestep must be positive and finite.")
        if self.done:
            return
        # Do not mark the exercise evaluated before student code has succeeded.
        if self.task == "arm_forward":
            self._forward()
        else:
            self._control(dt)
        self.evaluated = True
        self.time += dt

    def _forward(self):
        prediction = finite_vector(self.model.forward(self.q), 2, "Forward endpoint")
        T_0_e = np.asarray(self.model.forward_pose(self.q), dtype=float)
        if T_0_e.shape != (4, 4) or not np.all(np.isfinite(T_0_e)):
            raise ValueError('Arm pose must be a finite 4 x 4 homogeneous matrix.')
        T_w_e = self.robot.pose().matrix() @ T_0_e
        self.predictions = (tuple(T_w_e[:3, 3]),)
        self.model_error = max(float(np.linalg.norm(T_w_e[:3, 3] - self.points[-1])),
                               float(np.linalg.norm(prediction - T_0_e[:2, 3])))
        self.outcome = "OK" if self.model_error <= 1e-6 else "CHECK"

    def _control(self, dt):
        radius = np.linalg.norm(self.target_xy)
        if not abs(self.plant.l1 - self.plant.l2) <= radius <= self.plant.l1 + self.plant.l2 + 1e-12:
            self.outcome = "UNREACHABLE"
            self.stop()
            return
        if self.residual <= self.eps_pos:
            self.outcome = "DONE"
            self.stop()
            return
        velocity = finite_vector(self.controller.joint_velocities(self.q, self.target_xy), 2, "Joint velocity")
        if np.max(np.abs(velocity)) > self.controller.max_speed + 1e-9:
            raise ValueError("The controller exceeded its configured joint-speed limit.")
        candidate = self.q + dt * velocity
        if np.any(np.abs(candidate) > math.pi):
            self.outcome = "JOINT_LIMIT"
            self.stop()
            return
        self.q, self.dq = candidate, velocity
        if self.residual <= self.eps_pos:
            self.outcome = "DONE"
            self.stop()
