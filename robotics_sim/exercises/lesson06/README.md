# Lesson 6: Mobile manipulator

This is the final taught lesson. It combines the frames of Lesson 2, the base
controller of Lesson 3 and the planar 2R arm of Lesson 5. Grasping is outside
the course project requirements.

Choose **Lesson 6 - Mobile manipulator**, then **Position the base and reach a
target**. Use a duration of 30 s. Inspect **reference**, then select **student**
and complete these methods in [coordination.py](coordination.py):

| Method | Inputs | Output |
| --- | --- | --- |
| `world_tip` | base `pose`, arm endpoint, mounting offset | world endpoint, shape `(2,)` |
| `target_in_arm` | base `pose`, world target, mounting offset | arm-frame target, shape `(2,)` |
| `choose_base_goal` | base `pose`, world target, mounting offset, desired reach | base goal `(x, y, yaw)`, shape `(3,)` |

`pose.x`, `pose.y` and `pose.yaw` describe the base in the world. `mount` is the
arm origin in base coordinates, with parallel axes. Points and lengths use
metres, angles use radians. With `R = R(yaw)` and base translation `b`:

```text
world_tip = b + R @ (mount + tip_in_arm)
target_in_arm = R.T @ (target - b) - mount
base_goal_xy = target - R(goal_yaw) @ (mount + [reach, 0])
```

Choose `goal_yaw` toward the target from the initial base position. The default
target is `(2, 1)`, the mount is `(0.15, 0)` and the desired reach is `0.60` m.
For the 0.5 + 0.5 m arm, the target is initially unreachable. The expected base
goal is approximately `(1.32918, 0.66459, 0.46365)`.

Save and click **Reload exercise**. In `POSITION_BASE` the arm joints stay
fixed; after the base reaches its position and heading tolerances, `MOVE_ARM`
holds the base still and moves the endpoint. Student mode calls the saved
`StudentPoseController`, `StudentPlanarArm`, `StudentArmController` and
`StudentMobileGeometry` methods from Lessons 3, 5 and 6. Complete the earlier
blocks first. Reference mode explicitly selects the supplied comparisons;
unfinished Student methods raise an error and are never silently substituted.
The independent plant checks the frame
calculations. The arm moves kinematically in a horizontal plane at 0.35 m;
there are no obstacles, link collisions, gripper or contact dynamics in this lab.

The readout and **Export CSV** report phase, joint configuration, world
endpoint, residual, arm-target radius, frame-model error, wheel speeds and
outcome. Outcomes are `DONE`, `TIMEOUT`, `UNREACHABLE`, `JOINT_LIMIT` or `CHECK`
(frame calculation mismatch). An unfinished method raises `NotImplementedError`
only on Start/Step, leaving the initial scene available for inspection.

Before each run predict reachability and the base goal. Compare the default
case with a rotated start, a changed mount and a target behind the robot by
editing the constants at the top of `coordination.py`. Export before resetting.
The Italian theory, guided exercises and worked answers are in EDR.06;
EDR.07 is the separate take-home Escape the Lab assignment.
