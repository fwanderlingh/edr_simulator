"""Lesson 6: spatial homogeneous transforms, metres and radians."""

import numpy as np

START = (0.0, 0.0, 0.0)        # base (x, y, yaw)
BASE_HEIGHT = 0.15              # base frame origin above ground [m]
HEIGHT = 0.35                   # nominal world height of the horizontal arm [m]
TARGET = (2.0, 1.0, HEIGHT)      # endpoint target (x, y, z) in world coordinates [m]
MOUNT = (0.15, 0.0, HEIGHT - BASE_HEIGHT)  # O_m coordinates in the base frame [m]
REACH = 0.60                    # desired arm-frame target (REACH, 0) [m]
INITIAL = (0.2, 0.5)            # arm joints [rad]
EPS_POS = 0.01                  # world endpoint tolerance [m]


class StudentMobileGeometry:
    def world_tip(self, pose, tip_in_arm, mount):
        """Return shape (3,): spatial endpoint from xyz arm point and xyz mount."""
        # TODO: compose pose.matrix() @ T_b_m (4 x 4) and transform [x, y, z, 1].
        raise NotImplementedError("Complete world_tip in lesson06/coordination.py")

    def target_in_arm(self, pose, target, mount):
        """Return shape (3,): xyz world target expressed in the arm frame."""
        # TODO: invert the complete 4 x 4 T_w_m and transform the world point.
        raise NotImplementedError("Complete target_in_arm in lesson06/coordination.py")

    def choose_base_goal(self, pose, target, mount, reach):
        """Return base (x, y, yaw), requesting local target (reach, 0, 0)."""
        # TODO: choose yaw, rotate the xyz mount + [reach, 0, 0], then select x/y.
        raise NotImplementedError("Complete choose_base_goal in lesson06/coordination.py")
