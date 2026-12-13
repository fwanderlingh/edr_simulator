# Robotics teaching simulator

A Python laboratory for the course "Elementi di Robotica - Mod. 1" (Università di Genova), covering **lessons 1–6** in the desktop app:
simulation basics, coordinate frames, mobile-base kinematics and control, sensors,
local obstacle avoidance, and a planar 2R arm. The lesson exercise guides below
help you turn each model into an implementation that runs in the same
application. **Lesson 6 is the final taught lesson**, combining base and arm
geometry in a sequential mobile-manipulator lab. **Lesson 7** provides a static
escape-room scene preview for the take-home project. Interactions in that
assignment are geometric; grasping is not required.

![Screenshot of the simulator](img/sim_screenshot.png)

## Contents

- [Student quick start](#student-quick-start)
- [Using the desktop app](#using-the-desktop-app)
- [Math to NumPy cheat sheet](#math-to-numpy-cheat-sheet)
- [Lessons](#lessons)
  - [Lesson 1: System overview](#lesson-1-system-overview)
  - [Lesson 2: Frames and transformations](#lesson-2-frames-and-transformations)
  - [Lesson 3: Mobile base kinematics](#lesson-3-mobile-base-kinematics)
  - [Lesson 4: sensors and obstacle control](#lesson-4-sensors-and-obstacle-control)
  - [Lesson 5: Planar arm](#lesson-5-planar-arm)
  - [Lesson 6: Mobile manipulator](#lesson-6-mobile-manipulator)
  - [Lesson 7: Escape the Lab scene preview](#lesson-7-escape-the-lab-scene-preview)
- [Guided implementation workflow](#guided-implementation-workflow)
---
### Dev
- [Headless runs and CSV](#headless-runs-and-csv)
- [Developer setup](#developer-setup)
- [Minimal API](#minimal-api)
- [Next increments](#next-increments)
- [Saved settings](#saved-settings-windows-and-ubuntu)
- [Developer notes: viewport](#developer-notes-viewport)

## Student quick start

Keep the complete `simulator` folder in a writable location. The first launch
downloads a private Python 3.12 runtime and precompiled dependencies; later runs
can work offline. This is self-contained after setup, **not an offline installer**.

**Ubuntu Linux 22.04+:** open a terminal in the folder and run:

```bash
bash start-simulator.sh
```

**Windows 10/11, 64-bit:** double-click `start-simulator.cmd`.

No separately installed Python, Conda, compiler, administrator access, or
environment activation is required. On Windows, the `bootstrap/win-64` folder
supplies private Visual C++ runtime DLLs for the environment manager; no separate
VC Redistributable installation is required. Keep this folder with the launcher.
Ubuntu needs a desktop session for the GUI;
use headless mode on servers. For a class without internet, first run
`bash start-simulator.sh --setup-only` on Ubuntu or
`& './start-simulator.cmd' -SetupOnly` in PowerShell on each Windows machine.
Do not move or copy a created `.conda` runtime; distribute the source folder and
let each computer create its own environment.

For Module 1, choose **Lesson 2 - Frames and transformations** and
then **Module 1: Planar transforms**.

### Windows setup errors

If Windows reports missing `MSVCP140.dll`, `VCRUNTIME140.dll`, or
`VCRUNTIME140_1.dll`, update both `start-simulator.ps1` and the complete
`bootstrap` folder from the course distribution, then run `start-simulator.cmd`.
The launcher verifies and copies the supplied DLLs beside micromamba under
`.tools`; it does not install or change any system libraries.

If setup reports `Invalid package cache` followed by `remove_all: The directory
is not empty` under `.mamba\pkgs\https\...`, the local package cache is incomplete.
Windows path limits can cause this with recent micromamba versions; the final
launcher message about the connection does not identify the actual cause.

Close all simulator/installer windows, replace `start-simulator.ps1` with the
updated version from the course distribution, and double-click
`start-simulator.cmd` again with an internet connection. The updated launcher
uses micromamba **2.5.0** (release `2.5.0-2`) and a separate, shorter
`.mamba\pkgs-flat` cache, bypassing the damaged cache. Exercise files and an
already working `.conda` runtime are preserved; working installations do not
need another download.

If setup still fails, use a short writable folder such as `C:\robotica` if
available (avoid deeply nested or cloud-synced folders). Copy the source and
your exercise files there, leaving `.conda`, `.mamba`, and `.tools` behind,
then rerun the launcher to create a fresh runtime. Do not copy an existing
`.conda` runtime to a different path. If the error persists, send the instructor
the complete output, including the first libmamba error above the final message.

### Exercises you complete

Lesson 1 provides ready-to-run motion previews, including the square; no code
changes are needed. Select **Preview: square motion** and press **Start**.
Lessons 2–7 contain GUI exercises with `TODO` markers, including the Lesson 7
mission policy. The simulator reads your
saved changes when you click **Reload exercise**. Until you complete an
exercise, the app shows
"not implemented yet" with a yellow background instead of results.

| Lesson | File | Complete |
|---|---|---|
| 2 | `robotics_sim/exercises/lesson02/planar.py` | `solve_planar_task` (Module 1) |
| 2 | `robotics_sim/exercises/lesson02/spatial.py` | `solve_spatial_task` (Module 2) |
| 2 | `robotics_sim/exercises/lesson02/rpy.py` | `solve_rpy_task` (Module 2) |
| 2 | `robotics_sim/exercises/lesson02/quaternions.py` | `hamilton`, `solve_quaternion_task` (Module 2; wxyz) |
| 2 | `robotics_sim/exercises/lesson02/frames.py` | `point_in_world` (3D extension) |
| 3 | `robotics_sim/exercises/lesson03/kinematics.py` | `forward`, `inverse` (select **student**) |
| 3 | `robotics_sim/exercises/lesson03/proportional.py` | `StudentProportionalController.wheel_command` (first proportional controller) |
| 3 | `robotics_sim/exercises/lesson03/control.py` | `StudentPoseController.wheel_command` (reach one pose) |
| 3 | `robotics_sim/exercises/lesson03/waypoint.py` | `StudentWaypointController.wheel_command` (sequence the pose controller) |
| 4 | `robotics_sim/exercises/lesson04/rangefinder.py` | `StudentRangeStop.command` (front stop and hysteresis) |
| 4 | `robotics_sim/exercises/lesson04/avoidance.py` | `StudentSectors.summarize`, `StudentObstacleSupervisor.command` |
| 5 | `robotics_sim/exercises/lesson05/kinematics.py` | `StudentPlanarArm.forward`, `jacobian` |
| 5 | `robotics_sim/exercises/lesson05/control.py` | `StudentArmController.joint_velocities` |
| 6 | `robotics_sim/exercises/lesson06/coordination.py` | `StudentMobileGeometry.world_tip`, `target_in_arm`, `choose_base_goal` |
| 7 | `robotics_sim/exercises/lesson07/mission.py` | `StudentEscapeController.command`, reusing completed Student methods from Lessons 3–6 |

Finished solutions are provided by the instructor.
## Using the desktop app

Choose a lesson and task, then press **Start**. **Pause**, **Step**,
**Reset / Apply length**, and **Export CSV** control the activity. It starts
Ready and remains open when complete. Changing the task or resetting clears its
measurements, so export first if you need to keep them. The duration applies on
reset or when selecting another task. Close the window or choose **File > Exit**
to quit.

Resizing the window keeps the activity running. Scene updates are combined into
the regular frame refresh, while physics and measurements continue with the same
fixed timestep. Each frame also completes its pending paint work, so a busy
resize event queue cannot defer all drawing until the drag ends. An activity
that was paused stays paused.

The scene occupies the main workspace. The scrollable panel on the right groups
live measurements, the experiment description and the files to edit. An
**Exercise checks** card lists checks for the selected exercise: green checkmarks
mean passed, and red arrows mean failed or awaiting evaluation. **Passed** appears
only when every check is green. Checks update as you run; Reset clears run evidence.
They validate the selected activity and inputs, rather than every possible solution
input. Lesson 1 motion previews have no exercise checks. Drag the
divider between the scene and the panel to adjust their widths; your chosen
panel width is remembered on the next launch. Relevant
model and sensor selectors appear there only for their lessons. The state badge,
elapsed time and progress bar show whether the activity is ready, running,
paused or complete. The compact layout keeps the scene and run controls visible
on smaller windows.

Left-drag to orbit the 3D view, **middle-drag** or **Shift + left-drag** to pan,
and scroll to zoom.
Choose **View > Reset camera** to restore the activity's original centre, angles, and zoom.
**Labels...** controls label size and colors. **Frames** in the scene toolbar
toggles coordinate annotations. Axes are x red, y green, z blue; major ground
grid lines are 1 m apart, with lighter half-metre subdivisions. Contact shadows
and directional shading help distinguish the robot and obstacles. LiDAR hits
have green endpoints; dashed gray rays indicate no return within the range.

## Math to NumPy cheat sheet

Naming convention: `a_from_b` is the transform $T_{ab}$ that converts coordinates
from frame `b` to frame `a` (the pose of `b` expressed in `a`); `p_in_a` is point
`p` expressed in frame `a`. Frame names cancel along a chain:
`world_from_robot @ robot_from_sensor` gives `world_from_sensor`.

```python
import numpy as np
```

For planar transforms, $c=\cos\theta$ and $s=\sin\theta$. The rotation and
homogeneous transform matrices are:

```math
R(\theta)=\begin{bmatrix}c&-s\\s&c\end{bmatrix}
```

```math
T=\begin{bmatrix}R&t\\0&1\end{bmatrix}
```

| Math | Python (NumPy) | Notes |
|---|---|---|
| $\mathbf{p}=(x,y)^T$ | `p = np.array([x, y])` | 1D `float` array |
| homogeneous point $(x,y,1)^T$ | `np.append(p, 1)` | translation applies |
| homogeneous direction $(v_x,v_y,0)^T$ | `np.append(v, 0)` | free vector ignores translation |
| back to Cartesian | `ph[:2]` | drop the last component |
| $\cos\theta,\ \sin\theta$ | `np.cos(theta)`, `np.sin(theta)` | radians (`np.deg2rad(degrees)`) |
| $\mathrm{atan2}(y,x)$ | `math.atan2(y, x)` | direction angle in radians; y first, x second; preserves the quadrant; `import math` |
| $\sqrt{x^2+y^2}$ | `math.hypot(x, y)` | distance or vector magnitude; `import math` |
| rotation matrix $R(\theta)$ | `R = np.array([[c, -s], [s, c]])` | |
| homogeneous transform $T$ | `T = np.eye(3); T[:2, :2] = R; T[:2, 2] = t` | block assignment by slicing |
| rotation block of $T$ | `T[:2, :2]` | |
| translation of $T$ | `T[:2, 2]` | |
| matrix-vector product $A\mathbf{x}$ | `A @ x` | **not** `*` (element-wise) |
| composition $T_{ac}=T_{ab}\,T_{bc}$ | `a_from_c = a_from_b @ b_from_c` | order matters: $T_{ab}T_{bc}\ne T_{bc}T_{ab}$ |
| transpose $R^T$ | `R.T` | |
| rotation inverse $R^{-1}=R^T$ | `R.T` | rotations only |
| homogeneous inverse $T^{-1}$ | `np.linalg.inv(T)` | in general $T^{-1}\ne T^T$ |
| $T_{ba}=T_{ab}^{-1}$ | `b_from_a = np.linalg.inv(a_from_b)` | |

Worked examples:

Compose transforms:

```math
T_{ws}=T_{wr}T_{rs}
```

```python
world_from_sensor = world_from_robot @ robot_from_sensor
```

Transform a point:

```math
\tilde{p}_{w}=T_{ws}\begin{bmatrix}x_s\\y_s\\1\end{bmatrix}
```

```python
point_in_world = world_from_sensor @ np.append(point_in_sensor, 1)
```

Transform a direction:

```math
\tilde{d}_{w}=T_{ws}\begin{bmatrix}d_{x,s}\\d_{y,s}\\0\end{bmatrix}
```

```python
direction_in_world = world_from_sensor @ np.append(direction_in_sensor, 0)
```

The result of a homogeneous transform has one extra component (3 elements in
2D); take `[:2]` for Cartesian coordinates, e.g.
`point_in_world = (world_from_sensor @ np.append(point_in_sensor, 1))[:2]`.

Sanity check: the "from" frame of the matrix must match the frame of the vector
(`_from_sensor` with `_in_sensor`), and the result is in the "to" frame
(`world_from_` gives `_in_world`).
## Lessons

### Lesson 1: System overview

[Lesson 1 exercise details](robotics_sim/exercises/lesson01/README.md) cover
the scripted motion previews and the optional velocity-schedule extension.

### Lesson 2: frames and transformations

[Lesson 2 exercise details](robotics_sim/exercises/lesson02/README.md) cover
the planar transformation activity, the standalone Example 3.5 script,
Module 2 exercises on spatial transforms, RPY sensor-to-world conversion, and
quaternions, plus the optional 3D extensions.

### Lesson 3: mobile base kinematics

[Lesson 3 exercise details](robotics_sim/exercises/lesson03/README.md) describe
the differential-drive tasks, equations, reference model, and expected
ideal-kinematics assumptions.

The activities connect this model to odometry, target regulation, and waypoint
following.
Complete `StudentPoseController.wheel_command` in
[`lesson03/control.py`](robotics_sim/exercises/lesson03/control.py) for
**Reach a goal: pose control** and the behind-target test. Then complete
`StudentWaypointController.wheel_command` in
[`lesson03/waypoint.py`](robotics_sim/exercises/lesson03/waypoint.py) for
**Follow two waypoints**, reusing the pose controller. Choose **student** in
**CONTROLLER MODEL**, save and click **Reload exercise** after editing. Both files contain only
exercise settings and the student method; simulator support is in
`_control_runtime.py`. The matching references are
[`references/control.py`](robotics_sim/sim/references/control.py) and
[`references/waypoint_control.py`](robotics_sim/sim/references/waypoint_control.py).
Start with a maximum duration of 30 seconds. The GUI shows phase and completion
count; Export CSV records targets, errors, wheel speeds and DONE/TIMEOUT evidence.
Reach both position and heading tolerances at every target. Change `WHEEL_MAX`
in `control.py` to test the common wheel-speed saturation implemented by the student.
These exercises use simulator poses. Lesson 4 keeps that pose input and adds
rangefinder/LiDAR supervision of the same goal controller.

### Lesson 4: sensors and obstacle control

[Lesson 4 exercise details](robotics_sim/exercises/lesson04/README.md) cover
**Reach a goal: front rangefinder stop**, followed by Part II: observe the
supplied sensor in **Scan obstacles with 2D lidar**, then implement two methods
in **Reach a goal and avoid an obstacle**. Exercise 1 is `StudentSectors.summarize`
under **EXPERIMENT STAGE: sectors** (the default). Exercise 2 is
`StudentObstacleSupervisor.command` under **avoid**, using those sectors to select a fixed intermediate pose and
the completed Lesson 3 controller for both the intermediate and final goals. All goal control uses a full
`(x, y, yaw)` goal, including final-heading alignment. The LiDAR is already
functional; **Sensor mode** selects ideal or noisy measurements. The stage
explanation states which controller is active and whether motion is supplied
for observation.

Changing a stage, model or sensor mode automatically reloads saved exercise
code and resets the activity. Use **Reload exercise** after editing code while
keeping the same selections. Live measurements show sector minima, stop/release
thresholds, the active control phase and the applied body command. The window
title and implementation panel identify the simulator folder in use.

### Lesson 5: planar arm

[Lesson 5 exercise details](robotics_sim/exercises/lesson05/README.md) connect
the guided derivation to **Forward kinematics: endpoint** and
**Control the end-effector** in the
desktop app. Complete the arm model and controller methods, select the student
model and inspect endpoint predictions, residuals and joint
limits in the shared scene. **Export CSV** records the numerical evidence.

### Lesson 6: Mobile manipulator

[Lesson 6 exercise details](robotics_sim/exercises/lesson06/README.md) describe
the final taught lab. Select **Position the base and reach a target**, use a
30 s duration and complete the three frame/positioning methods. The supplied
Lesson 3 and 5 controllers execute `POSITION_BASE`, then `MOVE_ARM`, then
`DONE`. In student mode the selector uses your saved Lesson 3 pose controller,
Lesson 5 arm model/controller and Lesson 6 geometry, without reference fallback.
Complete those earlier blocks first. Export CSV
to compare the predicted base goal, arm reach and final world endpoint error.

### Lesson 7: Escape the Lab scene preview

Select **Lesson 7 - Escape the Lab (scene preview)** to inspect the final
laboratory setting. It appears immediately, with a stationary robot and the
same planar 2R arm used in the mission, equipment, barriers, a crate blocking
a switch and a medical kit.
Solid walls enclose the room; only the green exit portal is open. Orbit, pan
and zoom, or use **View > Reset camera** for an overview. This preview contains
no controller, interactive props or mission solution. **Start** only advances
time. See the [scene guide](robotics_sim/exercises/lesson07/README.md) for details.

Choose **Lesson 7 - Escape the Lab > Run the escape-room mission**, set 120 s,
then use **Start**, **Step**, **Reload exercise** and **Export CSV** as in the
earlier lessons. Complete `StudentEscapeController.command` in `lesson07/mission.py`.
The normal activity executes the saved Student files; there is no example or
instructor mode. Reload also refreshes the prerequisite Lesson 3–6 methods.
Export CSV additionally writes an adjacent folder with trajectory, event and
result JSON files. The scene-preview task remains available separately.

In the course repository this activity includes the completed mission and its
prerequisite Student methods, ready to run in the normal GUI. The public export
restores the unfinished exercises. Opening the exported mission shows its scene;
Start or Step reports **not implemented** until `command()` is completed.

The supplied environment provides the initially closed door, verified geometric
events and metric logging.

Reaching the crate triggers a one-second slide to the left; the mission waits
for it to finish. The button is level with the arm and visibly depresses and
returns when pressed. The door opens at full depression.
The medical kit stands on the floor, with its cross facing the robot's starting
side and its collection point at arm height. The teacher policy collects it
first, passing north of the small floor obstacle before moving the crate, and
exits with a smaller kit attached to the robot's rear. This optional objective
earns **10 bonus points** after a completed escape, in addition to the main
100-point rubric. Set `COLLECT_MEDKIT = False` in `lesson07/mission.py` to run
only the main mission. The results record `medkit_collected` and `bonus_points`.

Terminal runs remain available with the simulator's Python environment:

```powershell
# Windows, after the launcher has set up the runtime
.conda/python.exe -m robotics_sim.exercises.lesson07.run --output output/escape
```

```bash
# Ubuntu
.conda/bin/python -m robotics_sim.exercises.lesson07.run --output output/escape
```

Add `--gui` to watch the mission in PyBullet. The policy returns `MissionCommand`
with `NAVIGATE` and a base goal, `REACH` and target `crate`/`switch`/`medkit`, or `STOP`.
The selected Student implementations from Lessons 3–6 actually execute those
requests; incomplete methods stop with an error instead of falling back to a
reference. Runtime verification remains independent of student predictions.

Parameters are read from the saved exercises on each new run. For example,
Lesson 4's `BYPASS_DISTANCE` becomes `self.bypass_distance` in the active
supervisor, changing the stored intermediate goal during `DETOUR`. Tuning it
can improve time, path length or collision avoidance; it has no effect if no
detour occurs, and an unsuitable value can make performance worse. Save and
reload GUI exercises, or restart the terminal mission. `result.json` records
actual component classes, settings and call counts alongside the metrics.

Submit one ZIP with
source, reproduction instructions, configuration, CSV logs and a short PDF
report (about 2–4 pages). The course rubric assigns 50 points to mission
completion, 25 to completion time, 15 to collision avoidance and 10 to path
efficiency. The Italian EDR.07 handout specifies the common task and measures.

![Escape the Lab scene preview](img/escape_room_preview.png)

## Guided implementation workflow

**Reload exercise**, to the right of **Reset / Apply length**, loads the saved files for the
current lesson and resets the activity without closing the app. It preserves
the selected model, target and duration. Related files are refreshed together,
including the pose controller used by the waypoint exercise. If loading fails,
the error appears in the bottom bar; fix the file, save and retry the button.
**Reset / Apply length** uses the code already loaded. Changes to the simulator
core or the UI itself still require restarting the application.

All practical exercises run in the desktop app. Read the guided exercise first,
predict the result, then edit the `Student` method named in the exercise guide
and in the **YOUR IMPLEMENTATION** panel. Select the student model, save the
file and click **Reload exercise** to the right of **Reset / Apply length**. An unfinished
method names the file and function to
complete. After your attempt, use the reference model to compare the same
initial conditions, target and parameters.

Use **Pause** and **Step** to inspect the motion and **Export CSV** to retain
the measurements. The duration is the maximum available time: completing a
control task ends it early; reaching the limit without completion reports a
timeout. The optional Example 3.5 calculation is a separate terminal-only
numerical check; the graphical practical exercises use the UI.

---

## Headless runs and CSV

From a terminal in `simulator/`, use `--headless` to run an activity without a
display, `--csv` to export poses, or `--test` to run headless tests:

```bash
bash start-simulator.sh --lesson 2 --headless --csv output/frames.csv
bash start-simulator.sh --test
```

On Windows, use `& './start-simulator.cmd' -Lesson 2 -Headless -Csv output/frames.csv`
or `& './start-simulator.cmd' -Test`. CSV paths are relative to `simulator/`;
existing files are overwritten. Headless runs finish as fast as possible and
do not access desktop preferences. Both modes use a fixed timestep (`--dt`,
default 1/240 s); duration rounds up to a whole number of steps. Pose CSVs
contain ground-truth state after each step, with units in column names.

## Developer setup

Instructor comparison models are kept in `robotics_sim/sim/references/`,
separate from the student exercise files. The **reference** selectors use
these modules; they are included in the student export so comparison mode and
exercise checks work without an additional installation. This separation is
organizational: the distributed Python sources remain readable.

Development targets Python 3.12 (the code requires Python 3.10 or newer). From
the repository root, create the supplied Conda environment and install the
package in editable mode:

```bash
conda env create -f simulator/environment.yml
conda activate edr-simulator
conda install pytest
python -m pip install --no-build-isolation --no-deps -e ./simulator
python -m robotics_sim --lesson 2
python -m pytest simulator/tests
```

The environment supplies a precompiled PyBullet package, avoiding a native
build. Student exercise edits take effect on the next launch; no reinstall is
needed.

The Ubuntu and x86-64 Windows launchers use checked-in package locks; other
detected platforms resolve `environment.yml`. Regenerate the locks when
dependencies change. GitHub Actions tests the launchers on Windows and Ubuntu.

The desktop GUI tests are opt-in with `ROBOTICS_SIM_GUI_TEST=1` (Ubuntu CI uses
Xvfb); the remaining tests run without a display.

## Minimal API

```python
from robotics_sim import Pose, Robot, Simulator, World

with World(gui=True, dt=1 / 240) as world:
    robot = Robot(world, Pose(x=0, y=0, yaw=0))
    sim = Simulator(world, robot)
    robot.set_velocity(vx=0.2, vy=0.0, omega=0.1, frame="world")
    for _ in range(240):
        pose = sim.step()
    print(pose)
```

Manual `sim.step()` calls do not sleep. Each `World` owns an isolated physics
connection; the context manager disconnects it even if an exercise raises an
exception. All backend calls belong to `sim/` or `robots/`. Geometry and exercise
code do not call PyBullet.

## Next increments

The app provides the practical activities for Lessons 1–6. The course ends
with the mobile-manipulator lesson and a separate autonomous project:

| Lesson | Learning goal and next laboratory activity |
| --- | --- |
| 6 | Final taught lab: combine base and arm transforms, choose a reachable base pose and reach the target. |
| 7 (project) | Complete the mission state machine using actual Student controllers in the supplied event/metrics environment; submit code and a performance report in a ZIP. |

Each new block should expose a small Python interface so a student implementation
can replace the reference without editing the simulation loop. The first such
interface is `setup(world)` plus `update(robot, time, dt)`; later controller and
estimator interfaces can be added as the activities require them.

The mobile-base and sensor activities declare robots and issue commands inside
their lesson folders. Lesson 1 has one file per preview (`straight.py`, `circle.py`,
`square.py`); Lessons 2, 3, and 4 each use `activity.py`, whose `task` argument
selects the UI example. Lesson 4 also declares obstacles and attaches sensors
there. The UI lists these paths in bold alongside the formula exercise file.
Edit and save the source, then click **Reload exercise** to load changes.

The simulation core already supports `sim.register_robot(name, robot,
update=callback)` before the first step. Robots must belong to the same world
and have unique names and bodies. Each callback receives its robot, simulation
time, and timestep; all callbacks run before commands are applied and the shared
world advances once. `sim.stop()` clears commands for every registered robot.
`sim.robot` remains the primary robot used by today's UI and CSV output;
`sim.robots` exposes a read-only registry. Multi-robot selection, labels, and
measurements remain future UI work. Existing `program=` command sources remain
supported for compatibility, but new examples use explicit `update` callbacks.

Backend reference: [official PyBullet quickstart guide](https://github.com/bulletphysics/bullet3/blob/master/docs/pybullet_quickstart_guide/PyBulletQuickstartGuide.md.html).

## Saved settings (Windows and Ubuntu)

Both launchers use the same Python application and the same editable
**`simulator/settings.json`** file. No platform-specific settings file or Windows
registry entries are used. Settings are saved shortly after a change and again
when the application closes. Window resizing and camera dragging are debounced
so saving does not slow down rendering.

Close the application before editing the JSON, then reopen it. You can copy the
file between Windows and Ubuntu. [`settings.example.json`](settings.example.json)
contains all supported keys with default values:

| Keys | Meaning |
| --- | --- |
| `width`, `height`, `x`, `y`, `maximized` | Normal window size/position in pixels and maximized state |
| `sidebar_width` | Width of the right panel in pixels, limited to keep both panes usable |
| `lesson`, `task`, `duration` | Last selected activity and length in seconds |
| `kinematics` | Lesson 3 wheel-kinematics or waypoint-controller model: `reference` or `student` |
| `exercise_model` | Estimator, supervisor and arm exercise model: `reference` or `student` |
| `sensor_mode` | Lesson 4 measurements: `ideal` or `noisy` |
| `avoidance_stage` | Exercise: `sectors` (default) or `avoid` |
| `estimation_stage` | Estimation experiment: `encoder`, `imu`, or `both` (default) |
| `show_frames` | Display coordinate-frame annotations |
| `label_size` | Text size, 8–36 points |
| `label_color`, `label_background`, `label_background_color` | Text color, background enabled, and background color |
| `label_background_transparency` | Background transparency percentage: 0 is opaque, 100 is clear |
| `camera_yaw`, `camera_pitch`, `camera_distance` | Camera angles in degrees and distance in metres |

Colors can be hexadecimal RGB strings, such as `"#172d3d"`. Activity IDs match
the keys in [`robotics_sim/session.py`](robotics_sim/session.py). Missing or
invalid values fall back to defaults. Windows
are kept within the current display bounds when restored. The simulator reopens
in Ready state; it does not restore a running simulation or previous measurements.
Explicit `--lesson`/`--duration` options (or `-Lesson`/`-Duration` on Windows)
override saved choices. Headless runs do not read or modify desktop preferences.
Delete `settings.json` to restore defaults; this personal file is ignored by Git.

## Developer notes: viewport

The interactive renderer targets the opaque boxes and cylinders used by current
lessons, with directional shading and simple planar contact shadows. The arm
is drawn from its kinematic chain. The enclosed escape-room preview uses cached
BSP splitting and ordering for correct wall/prop occlusion while orbiting.
The partition is reused until body poses change. Other compact lesson scenes
retain their simpler depth ordering. Mesh materials and transparency require
a different rendering backend.
`Camera.render()` is available for explicit raster captures, but the app uses
the canvas renderer.

Run `tools/benchmark_viewport.py --compare-raster` with the simulator's environment
to compare canvas paint times with raster capture. It requires a desktop or Xvfb;
timings depend on the machine and display.
