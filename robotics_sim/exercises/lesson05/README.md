# Lesson 5: planar arm kinematics and control

All practical activities are in the same desktop application. Select **Lesson 5 -
Planar arm** and choose an activity. Use **Student** for your implementation and
**reference** for comparison after your own attempt. Save source changes and
click **Reload exercise** before repeating the experiment.

Experiment settings are at the top of the exercise files:

- [kinematics.py](kinematics.py): `L1`, `L2` (metres), `DEFAULT_INITIAL`
  (joint angles in radians), and `DEFAULT_TARGET` (endpoint coordinates in metres).
- [control.py](control.py): `GAIN`, `DAMPING`, `MAX_SPEED` (rad/s), and `EPS_POS`
  (arrival tolerance in metres).

Both links default to 0.5 m, with endpoint target `(0.5, 0.5)` m.
Both student and reference activities use these settings. The target can also
be entered in the **TARGET** panel. Save changes and click **Reload exercise**;
all source edits for this lesson belong in these two exercise files.

The supplied base classes in `_runtime.py` initialize and validate the model and
controller settings. `StudentPlanarArm` and `StudentArmController` inherit that
initialization; complete the exercise methods in their respective files.

## Part I: predict, implement and inspect

1. Solve the guided forward-kinematics exercise in the notes. Compose the
   homogeneous transforms, then read position and orientation from the result.
   `q2` is relative to link 1.
2. Complete `StudentPlanarArm.forward_pose` in [kinematics.py](kinematics.py)
   by composing two **4 x 4** spatial transforms. The links move in local `z = 0`,
   but their poses retain all three spatial axes. `forward_pose(q)[:3, 3]` is the
   3D endpoint; `forward(q)` selects `forward_pose(q)[:2, 3]` for the two-coordinate
   control task. Complete `forward` with that selection. Choose
   **Forward kinematics: endpoint** and press **Step**. The teal arm follows an
   independent plant; the purple endpoint is your prediction. The result is
   `OK` or `CHECK`, with the numerical error in the measurements panel.
3. Repeat for the guided exercise's configurations by changing `DEFAULT_INITIAL`
   in `kinematics.py` and reloading the exercise. Export the CSV and compare predicted
   and measured endpoint positions.

Unfinished student methods report the method to complete; loading the exercise
still leaves the scene available for inspection. The app does not silently
substitute a reference solution for student code.

## Part II: control the endpoint

Implement `StudentPlanarArm.jacobian` in [kinematics.py](kinematics.py), then
`StudentArmController.joint_velocities` in [control.py](control.py). First derive the
Jacobian and reason about the allowed endpoint directions in a singular pose.
The controller computes Cartesian error and the desired endpoint velocity. The
supplied `pseudoinverse(J, damping)` function is already imported in `control.py`.
Apply it to `self.model.jacobian(q)`, passing `self.damping`. It returns the damped
pseudoinverse matrix; multiply that matrix by the desired Cartesian velocity
using `@` to obtain joint velocities. Its numerical implementation is supplied;
complete the feedback and apply a common speed scale to respect `max_speed`.

Choose **Control the end-effector**, enter the desired target, apply Reset and
press **Start**. Pause or single-step to inspect the transient. The duration is
a timeout, not a prescribed arrival time. The initial joints are `(0.2, 0.5)`,
with `EPS_POS = 0.001` m as the default Cartesian completion tolerance. Exported values include joint
configuration, actual endpoint, residual, joint speed and outcome.

Compare `DONE`, `TIMEOUT`, `JOINT_LIMIT` and `UNREACHABLE`; a stopped arm need not
have reached its target. Joints are limited to `[-pi, pi]` and speeds to the
controller's `max_speed`. Reduce `MAX_SPEED` in [control.py](control.py), save,
click **Reload exercise** and repeat with the same target. Keep the default
`DAMPING`. To observe a singular configuration, set `DEFAULT_INITIAL` in
[kinematics.py](kinematics.py) to `(0, 0)` and target `(0.5, 0)`, reload and reset. Compare the
nonzero residual with a repeat from a bent configuration.

The plant integrates prescribed joint velocities. The common application draws
the chain, goals and predictions; it does not simulate contact, grasp forces or
collision-free paths. Instructor models are
kept separately in the simulator's [reference package](../../sim/references/planar_arm.py), and worked results are in the
notes' final appendix.
