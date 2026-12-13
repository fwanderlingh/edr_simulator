"""Lesson 5, Parts 1–2: implement the planar-arm model in metres and radians."""

import math
import numpy as np

from ._runtime import PlanarArm


# Shared geometry and scene settings for student and reference activities.
# Save changes and click Reload exercise; gui.py requires no student edits.
L1 = 0.5                       # first link length [m]
L2 = 0.5                       # second link length [m]
DEFAULT_INITIAL = (0.2, 0.5)    # initial (q1, q2) [rad], within [-pi, pi]
DEFAULT_TARGET = (0.5, 0.5)     # default endpoint target (x, y) [m]; editable in the UI


class StudentPlanarArm(PlanarArm):
    def forward_pose(self, q):
        """Return the 4 x 4 end-effector pose in the arm frame (local z = 0)."""
        # TODO: compose the two spatial homogeneous link transforms.
        raise NotImplementedError(
            "Complete StudentPlanarArm.forward_pose in exercises/lesson05/kinematics.py"
        )

    def forward(self, q):
        """Return the two controlled coordinates, selected from the spatial pose."""
        # TODO: select x/y from the translation column of forward_pose(q).
        # TODO: implement the behavior described above.
        raise NotImplementedError(
            "Complete StudentPlanarArm.forward in exercises/lesson05/kinematics.py"
        )

    def jacobian(self, q):
        """Return a 2 x 2 matrix mapping joint speeds to endpoint speed."""
        # TODO: differentiate each component of forward() with respect to q.
        # TODO: implement the behavior described above.
        raise NotImplementedError(
            "Complete StudentPlanarArm.jacobian in exercises/lesson05/kinematics.py"
        )
