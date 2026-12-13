# Lesson 6: Mobile manipulator

This is the final taught lesson. It combines the frames of Lesson 2, the base
controller of Lesson 3 and the planar 2R arm of Lesson 5. Grasping is outside
the course project requirements.

Choose **Lesson 6 - Mobile manipulator**, then **Position the base and reach a
target**. Use a duration of 30 s. Inspect **reference**, then select **student**
and complete these methods in [coordination.py](coordination.py):

| Method | Inputs | Output |
| --- | --- | --- |
| `world_tip` | base `pose`, xyz arm endpoint, xyz manipulator-base position | xyz world endpoint, shape `(3,)` |
| `target_in_arm` | base `pose`, xyz world target, xyz manipulator-base position | xyz arm-frame target, shape `(3,)` |
| `choose_base_goal` | base `pose`, world target, manipulator-base position, desired reach | base goal `(x, y, yaw)`, shape `(3,)` |

`pose.matrix()` is the **4 x 4** spatial base pose, including its height.
Its translation column `pose.matrix()[:3, 3]` contains the world coordinates
of the base origin `O_b`, written as `^w O_b` in EDR.02 and EDR.06.
`mount` contains the coordinates of the manipulator-base origin `O_m` expressed in
the base frame, written as `^b O_m` in EDR.02 and EDR.06. The axes
are parallel. Points and lengths use metres; angles use radians. First compose
the mobile-base and manipulator-base poses:

```python
mount_position = np.asarray(mount)
T_b_m = np.eye(4)
T_b_m[:3, 3] = mount_position
T_w_m = pose.matrix() @ T_b_m
```

When the arm pose is available, compose the complete end-effector pose first,
then read its translation column:

```python
T_m_e = arm.forward_pose(q)
T_w_e = pose.matrix() @ T_b_m @ T_m_e
tip_world = T_w_e[:3, 3]
```

`world_tip` and `target_in_arm` receive points. Transform their homogeneous
coordinates `(x, y, z, 1)` using the same composed pose:

```python
world_tip = (T_w_m @ np.r_[tip_in_arm, 1.0])[:3]
target_in_arm = np.linalg.solve(T_w_m, np.r_[target, 1.0])[:3]
```

Choose `goal_yaw` toward the target from the initial base position. The default
target is `(2, 1, 0.35)`, the manipulator-base origin is at `(0.15, 0, 0.20)` in the mobile-base frame and the desired reach is `0.60` m.
For the 0.5 + 0.5 m arm, the target is initially unreachable. The expected base
goal is approximately `(1.32918, 0.66459, 0.46365)`.

For `choose_base_goal`, use the spatial rotation `Rz(goal_yaw)` and compute
`origin_goal = target - Rz @ (mount_position + [reach, 0, 0])`; return its x/y coordinates
and yaw to the ground-base controller. `BASE_HEIGHT = 0.15` m is fixed. The
target must have local z approximately zero: moving the base cannot correct a
height mismatch. Only after this check does the arm controller use the local
x/y coordinates and the 2 x 2 task Jacobian from Lesson 5. A 3 x 3 spatial
rotation is only the rotation block of a 4 x 4 homogeneous pose.

Save and click **Reload exercise**. In `POSITION_BASE` the arm joints stay
fixed; after the base reaches its position and heading tolerances, `MOVE_ARM`
holds the base still and moves the endpoint. Student mode calls the saved
`StudentPoseController`, `StudentPlanarArm`, `StudentArmController` and
`StudentMobileGeometry` methods from Lessons 3, 5 and 6. Complete the earlier
blocks first. Reference mode explicitly selects the supplied comparisons;
unfinished Student methods raise an error and are never silently substituted.
The independent plant checks the frame
calculations in xyz. The arm moves kinematically in a horizontal plane at 0.35 m;
there are no obstacles, link collisions, gripper or contact dynamics in this lab.

The readout and **Export CSV** report phase, joint configuration, world
endpoint (including `tip_z_m`), target (`target_z_m`), residual, arm-target radius, frame-model error, wheel speeds and
outcome. Outcomes are `DONE`, `TIMEOUT`, `UNREACHABLE`, `JOINT_LIMIT` or `CHECK`
(frame calculation mismatch). An unfinished method raises `NotImplementedError`
only on Start/Step, leaving the initial scene available for inspection.

Before each run predict reachability and the base goal. Compare the default
case with a rotated start, a changed manipulator-base position and a target behind the robot by
editing the constants at the top of `coordination.py`. Export before resetting.
Also try `TARGET = (2, 1, 0.60)`: this must report `UNREACHABLE`, despite a
possible horizontal approach.
The Italian theory, guided exercises and worked answers are in EDR.06;
EDR.07 is the separate take-home Escape the Lab assignment.
