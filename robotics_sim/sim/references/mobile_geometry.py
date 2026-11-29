"""Comparison geometry for Lesson 6; controllers reuse Lessons 3 and 5."""

import math
import numpy as np


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class ReferenceMobileGeometry:
    def world_tip(self, pose, tip_in_arm, mount):
        return np.array([pose.x, pose.y]) + rotation(pose.yaw) @ (np.asarray(mount) + tip_in_arm)

    def target_in_arm(self, pose, target, mount):
        return rotation(pose.yaw).T @ (np.asarray(target) - [pose.x, pose.y]) - mount

    def choose_base_goal(self, pose, target, mount, reach):
        dx, dy = target[0] - pose.x, target[1] - pose.y
        yaw = math.atan2(dy, dx) if dx or dy else pose.yaw
        xy = np.asarray(target) - rotation(yaw) @ (np.asarray(mount) + [reach, 0])
        return (*xy, yaw)
