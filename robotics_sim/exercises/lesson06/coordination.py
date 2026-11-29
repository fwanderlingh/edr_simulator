"""Lesson 6: planar geometry, metres and radians; edit only the three methods."""

import numpy as np

START = (0.0, 0.0, 0.0)        # base (x, y, yaw)
TARGET = (2.0, 1.0)             # endpoint target in world coordinates
MOUNT = (0.15, 0.0)             # arm origin in base coordinates; no relative yaw
HEIGHT = 0.35                   # horizontal arm plane [m]
REACH = 0.60                    # desired arm-frame target (REACH, 0) [m]
INITIAL = (0.2, 0.5)            # arm joints [rad]
EPS_POS = 0.01                  # world endpoint tolerance [m]


class StudentMobileGeometry:
    def world_tip(self, pose, tip_in_arm, mount):
        """Return shape (2,): endpoint in world from base pose, arm point, mount."""
        # TODO: rotate mount + tip_in_arm, then add the base translation.
        raise NotImplementedError("Complete world_tip in lesson06/coordination.py")

    def target_in_arm(self, pose, target, mount):
        """Return shape (2,): world target expressed in the arm mounting frame."""
        # TODO: undo the base translation and rotation, then subtract mount.
        raise NotImplementedError("Complete target_in_arm in lesson06/coordination.py")

    def choose_base_goal(self, pose, target, mount, reach):
        """Return (x, y, yaw) placing target at (reach, 0) in the arm frame."""
        # TODO: face the target and account for both mount and desired reach.
        raise NotImplementedError("Complete choose_base_goal in lesson06/coordination.py")
