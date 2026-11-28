"""Lesson 5, Part 2: implement Cartesian-error feedback and joint-speed limits."""

import math
import numpy as np

from ._runtime import ArmController, pseudoinverse


# Shared control settings for student and reference activities.
# Geometry, initial joints and default target are in kinematics.py.
GAIN = 1.5          # Cartesian-error feedback gain [1/s]
DAMPING = 0.05      # positive damping for the supplied pseudoinverse function
MAX_SPEED = 1.0     # maximum absolute joint speed [rad/s]
EPS_POS = 1e-3      # endpoint arrival tolerance [m]


class StudentArmController(ArmController):
    def joint_velocities(self, q, target):
        """Return two finite joint velocities in rad/s.

        Use self.model.forward(q) for the current position. Apply the supplied
        pseudoinverse to self.model.jacobian(q), passing self.damping; it returns
        a matrix to multiply by the desired Cartesian velocity using @.
        Apply the same scale to both joint velocities so neither exceeds
        self.max_speed in absolute value.
        """
        # TODO: error -> desired velocity -> pseudoinverse(J, self.damping) @ desired_velocity -> limit.
        # TODO: implement the behavior described above.
        raise NotImplementedError(
            "Complete StudentArmController.joint_velocities in exercises/lesson05/control.py"
        )
