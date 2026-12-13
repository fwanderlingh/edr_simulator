"""Spatial frame composition for Lesson 6; controllers reuse Lessons 3 and 5."""

import math
import numpy as np

from robotics_sim.geometry.rotations import rpy_to_matrix
from robotics_sim.geometry.transforms import homogeneous, inverse, transform_point


def arm_mount_pose(mount):
    """4 x 4 mounting pose; mount contains the coordinates of O_m in the base frame."""
    return homogeneous(np.eye(3), np.asarray(mount, dtype=float))


class ReferenceMobileGeometry:
    def world_tip(self, pose, tip_in_arm, mount):
        T_w_m = pose.matrix() @ arm_mount_pose(mount)
        return transform_point(T_w_m, tip_in_arm)

    def target_in_arm(self, pose, target, mount):
        T_w_m = pose.matrix() @ arm_mount_pose(mount)
        return transform_point(inverse(T_w_m), target)

    def choose_base_goal(self, pose, target, mount, reach):
        dx, dy = target[0] - pose.x, target[1] - pose.y
        yaw = math.atan2(dy, dx) if dx or dy else pose.yaw
        offset = rpy_to_matrix(0, 0, yaw) @ (np.asarray(mount) + [reach, 0, 0])
        base_position = np.asarray(target) - offset
        # The mobile base controls x, y and yaw, with fixed ground height.
        return (*base_position[:2], yaw)
