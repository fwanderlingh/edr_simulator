"""Instructor comparison models for the Lesson 5 planar-arm exercises."""

import math
import numpy as np

from robotics_sim.exercises.lesson05._runtime import ArmController, PlanarArm, pseudoinverse


class ReferencePlanarArm(PlanarArm):
    def forward(self, q):
        q1, q2 = q
        return np.array([self.l1*math.cos(q1) + self.l2*math.cos(q1+q2),
                         self.l1*math.sin(q1) + self.l2*math.sin(q1+q2)])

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


