"""Instructor comparison models for the Lesson 5 planar-arm exercises."""

import math
import numpy as np

from robotics_sim.exercises.lesson05._runtime import ArmController, PlanarArm, pseudoinverse


class ReferencePlanarArm(PlanarArm):
    def forward_pose(self, q):
        """Compose spatial link poses; both joint axes are the local z axis."""
        transforms = []
        for angle, length in zip(q, (self.l1, self.l2)):
            c, s = math.cos(angle), math.sin(angle)
            transforms.append(np.array([[c, -s, 0, length*c],
                                         [s, c, 0, length*s],
                                         [0, 0, 1, 0], [0, 0, 0, 1]]))
        return transforms[0] @ transforms[1]

    def forward(self, q):
        return self.forward_pose(q)[:2, 3].copy()

    def jacobian(self, q):
        q1, q2 = q
        s1, c1 = math.sin(q1), math.cos(q1)
        s12, c12 = math.sin(q1+q2), math.cos(q1+q2)
        return np.array([[-self.l1*s1-self.l2*s12, -self.l2*s12],
                         [self.l1*c1+self.l2*c12, self.l2*c12]])

class ReferenceArmController(ArmController):
    def joint_velocities(self, q, target):
        error = np.asarray(target)-self.model.forward(q)
        jac = self.model.jacobian(q)
        velocity = pseudoinverse(jac, self.damping) @ (self.gain*error)
        peak = np.max(np.abs(velocity))
        if peak > self.max_speed:
            scale = self.max_speed / peak
            velocity *= scale
        return velocity


