"""Supplied sequential base/arm lab; independent plant, no grasp/contact model."""

import math
import numpy as np

from robotics_sim import DifferentialDriveRobot, Pose
from robotics_sim.exercises.lesson03 import control as pose_exercise
from robotics_sim.exercises.lesson03._control_runtime import controller_parameters
from robotics_sim.exercises.lesson05 import control as arm_exercise, kinematics as arm_kinematics
from robotics_sim.exercises.lesson05.gui import finite_vector
from robotics_sim.sim.references.control import ReferencePoseController
from robotics_sim.sim.references.planar_arm import ReferenceArmController, ReferencePlanarArm
from robotics_sim.sim.references.mobile_geometry import ReferenceMobileGeometry, arm_mount_pose
from robotics_sim.geometry.transforms import transform_point
from . import coordination as settings


class MobileArmActivity:
    extra_columns = ("phase", "q1_rad", "q2_rad", "tip_x_m", "tip_y_m", "tip_z_m",
                     "target_x_m", "target_y_m", "target_z_m", "residual_m", "reach_m",
                     "model_error_m", "left_rad_s", "right_rad_s", "outcome")

    def __init__(self, world, model="reference"):
        self.world, self.model_name = world, model
        self.robot = DifferentialDriveRobot(world, Pose(x=settings.START[0], y=settings.START[1],
                                                       z=settings.BASE_HEIGHT, yaw=settings.START[2]))
        self.mount = finite_vector(settings.MOUNT, 3, "Mount")
        self.target_xyz = finite_vector(settings.TARGET, 3, "Target")
        self.q = finite_vector(settings.INITIAL, 2, "Initial joints").copy()
        if np.any(np.abs(self.q) > math.pi):
            raise ValueError("Initial joints must be within [-pi, pi].")
        self.height, self.eps_pos = settings.HEIGHT, settings.EPS_POS
        if not all(math.isfinite(x) and x > 0 for x in (self.height, self.eps_pos, settings.REACH)):
            raise ValueError("Height, tolerance and desired reach must be positive and finite.")
        self.plant = ReferencePlanarArm()
        self.arm_model = arm_kinematics.StudentPlanarArm() if model == 'student' else self.plant
        controller_class = arm_exercise.StudentArmController if model == 'student' else ReferenceArmController
        self.arm_controller = controller_class(self.arm_model)
        self.truth = ReferenceMobileGeometry()
        self.geometry = settings.StudentMobileGeometry() if model == "student" else self.truth
        self.base_controller = None
        self.base_goal = None
        self.phase, self.outcome = "POSITION_BASE", "RUNNING"
        self.evaluated, self.model_error = False, None
        self.predictions = ()

    @property
    def done(self):
        return self.outcome != "RUNNING"

    @property
    def target(self):
        return tuple(self.target_xyz)

    @property
    def points(self):
        q1, _ = self.q
        local = (np.zeros(3), self.plant.l1 * np.array([math.cos(q1), math.sin(q1), 0]),
                 self.plant.forward_pose(self.q)[:3, 3])
        T_w_m = self.robot.pose().matrix() @ arm_mount_pose(self.mount)
        return np.array([transform_point(T_w_m, point) for point in local])

    @property
    def residual(self):
        return float(np.linalg.norm(self.target_xyz - self.points[-1]))

    @property
    def reach(self):
        local = self.truth.target_in_arm(self.robot.pose(), self.target_xyz, self.mount)
        return float(np.linalg.norm(local[:2]))

    @property
    def extra_values(self):
        return (self.phase, *self.q, *self.points[-1], *self.target_xyz, self.residual,
                self.reach, "" if self.model_error is None else self.model_error,
                *self.robot.wheel_velocities, self.outcome)

    @property
    def readout(self):
        return (f"Phase: {self.phase} | {self.outcome}\n"
                f"Arm target radius: {self.reach:.3f} m | Endpoint error: {self.residual:.4f} m\n"
                f"q1 / q2: {self.q[0]:.3f} / {self.q[1]:.3f} rad\n"
                f"Geometry, base and arm: {self.model_name} (saved Lesson 3/5/6 implementations).")

    def stop(self):
        self.robot.set_velocity()

    def timeout(self):
        if not self.done:
            self.outcome = "TIMEOUT"
        self.stop()

    def step(self, dt):
        if self.done:
            return
        pose = self.robot.pose()
        controlled_tip = finite_vector(self.arm_model.forward(self.q), 2, 'Arm endpoint')
        tip_pose = np.asarray(self.arm_model.forward_pose(self.q), dtype=float)
        if tip_pose.shape != (4, 4) or not np.all(np.isfinite(tip_pose)):
            raise ValueError('Arm pose must be a finite 4 x 4 homogeneous matrix.')
        tip = tip_pose[:3, 3]
        predicted = finite_vector(self.geometry.world_tip(pose, tip, self.mount), 3, "World endpoint")
        local = finite_vector(self.geometry.target_in_arm(pose, self.target_xyz, self.mount), 3, "Arm target")
        self.model_error = max(float(np.linalg.norm(predicted - self.points[-1])),
                               float(np.linalg.norm(controlled_tip - tip[:2])),
                               float(np.linalg.norm(local - self.truth.target_in_arm(pose, self.target_xyz, self.mount))))
        self.predictions = (tuple(predicted),)
        self.evaluated = True
        if self.model_error > 1e-6:
            self.outcome = "CHECK"
            self.stop()
            return
        if abs(local[2]) > 1e-6:
            self.outcome = "UNREACHABLE"
            self.stop()
            return
        if self.base_goal is None:
            self.base_goal = finite_vector(self.geometry.choose_base_goal(pose, self.target_xyz, self.mount,
                                                                         settings.REACH), 3, "Base goal")
            goal_pose = Pose(x=self.base_goal[0], y=self.base_goal[1], z=pose.z, yaw=self.base_goal[2])
            goal_local = self.truth.target_in_arm(goal_pose, self.target_xyz, self.mount)
            radius = np.linalg.norm(goal_local[:2])
            if not abs(self.plant.l1 - self.plant.l2) + 0.05 <= radius <= self.plant.l1 + self.plant.l2 - 0.05:
                self.outcome = "UNREACHABLE"
                self.stop()
                return
            controller_class = pose_exercise.StudentPoseController if self.model_name == 'student' else ReferencePoseController
            self.base_controller = controller_class(goals=(tuple(self.base_goal),), **controller_parameters())
        if self.phase == "POSITION_BASE":
            motor = self.robot.motor_model
            self.robot.set_wheel_velocities(*self.base_controller.wheel_command(pose, motor.wheel_radius, motor.track_width))
            if self.base_controller.done:
                self.stop()
                self.phase = "MOVE_ARM"
            return
        self.stop()
        if not abs(self.plant.l1 - self.plant.l2) <= self.reach <= self.plant.l1 + self.plant.l2:
            self.outcome = "UNREACHABLE"
        elif self.residual <= self.eps_pos:
            self.phase = self.outcome = "DONE"
        else:
            dq = finite_vector(self.arm_controller.joint_velocities(self.q, local[:2]), 2, 'Joint speeds')
            if np.max(np.abs(dq)) > self.arm_controller.max_speed + 1e-9:
                raise ValueError('The selected controller exceeded its joint-speed limit.')
            candidate = self.q + dt * dq
            if np.any(np.abs(candidate) > math.pi):
                self.outcome = "JOINT_LIMIT"
            else:
                self.q = candidate
