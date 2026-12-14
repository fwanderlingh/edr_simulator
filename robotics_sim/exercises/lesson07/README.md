# Lesson 7: Escape the Lab - scene preview

Choose **Lesson 7 - Escape the Lab (scene preview)**, then **Explore the final
escape-room scene**. The complete set appears immediately in Ready. Orbit,
pan and zoom to show it to the class; **View > Reset camera** restores its
overview. On Windows you can also launch `start-simulator.cmd -Lesson 7`;
on Ubuntu, use `bash start-simulator.sh --lesson 7`.

![Escape the Lab scene preview](../../../img/escape_room_preview.png)

The scene follows the course escape-room plan and takes visual cues from its
Area 86 image: a compact laboratory with modular equipment, barriers on feet,
stacked crates, a control console on a raised deck and high-visibility rails.
There is a stationary mobile base with the mission's planar 2R arm, a crate in front
of a red switch, an optional first-aid kit and a green exit portal. Labels name
the main objects without marking a route or an action sequence.

Solid walls close all four sides of the room. Only the 1.5 m north-wall exit
is open; its door leaf is parked overhead. The opening is intentional for this
scene preview, rather than an automatically unlocked door. The room's inner
dimensions are 8.8 by 7 m. Low walls make the interior visible while their
collision geometry encloses the base.

This is a static environment preview. The arm shares its link lengths, manipulator-base
frame, initial joints and desktop drawing with the mission. Zoom and
`ARM_THICKNESS_SCALE` in `robotics_sim/app.py` affect both views identically.
The joints stay at their initial angles; the switch, crates and medical kit are fixed props
in the preview. The kit stands on the floor, with its handle centred at the arm's
0.35 m height and its cross facing west toward the robot's starting side.
No controller, perception pipeline, grasping, door trigger, waypoint route,
scoring or mission solution is included. **Start** and **Step** only advance
the shared simulation clock; they leave the scene stationary.

To change the set, edit [activity.py](activity.py), save, then click **Reload
exercise**. `setup(world)` constructs it using solid-colour primitive shapes;
`update` issues only a zero-velocity command. The scene uses the existing
retained viewport, with no texture assets, imported meshes or additional
rendering dependencies. A cached partition of the solid faces maintains
occlusion while orbiting, including long perimeter walls; it is rebuilt only
if an object's pose changes. Room dimensions, opening and overview camera are
declared at the top of the file.

## Take-home project (EDR.07)

Lesson 6 is the final taught lesson; Lesson 7 is an independent final assignment.
The scene-preview task above remains available. For the actual student activity,
choose **Lesson 7 - Escape the Lab > Run the escape-room mission**, set **120 s**,
and use the normal **Start**, **Step**, **Reload exercise** and **Export CSV**
buttons. Complete [`StudentEscapeController.command`](mission.py), reusing
your saved Student controllers from Lessons 3–6. Reload refreshes all these
files. There is no example mode: the activity runs the current Student files.
Export CSV also saves a folder with the trajectory, events and result JSON.

The course repository includes the completed mission, optional medkit collection and its prerequisite
Student methods, so this same activity runs directly in the normal GUI.
The public student export replaces them with TODO exercises: the scene opens,
but Start or Step shows **Exercise not implemented yet: Mission not implemented**
until `StudentEscapeController.command` is completed. No benchmark or separate
PyBullet window is needed for the normal desktop activity.

The file follows the earlier controller exercises: `StudentEscapeController`
inherits the supplied `EscapeController` from [`_runtime.py`](_runtime.py).
Only `command` is an exercise. Set `INITIAL_PHASE`, `REACH`, `WAYPOINTS` and
`EXIT_WAYPOINTS` at the top of `mission.py`; the inherited initializer provides
`self.components`, `self.phase`, `self.reach`, `self.waypoints`,
`self.exit_waypoints`, `self.index = 0` and `self.goal = None`.

The shared environment supplies the closed door, geometric crate/switch events
and performance logging. To run from the terminal instead, use the simulator's
Python environment:

```powershell
# Windows
.conda/python.exe -m robotics_sim.exercises.lesson07.run --output output/escape
```

```bash
# Ubuntu
.conda/bin/python -m robotics_sim.exercises.lesson07.run --output output/escape
```

Add `--gui` to view the PyBullet scene. The environment API and independent
checks are in [`sim/escape_room.py`](../../sim/escape_room.py). Return a
`MissionCommand` with `NAVIGATE` and goal `(x,y,yaw)`, `REACH` and target
`crate`/`switch`/`medkit`, or `STOP`. `observation` contains time, pose, base arrival and
verified crate/door/exit flags, plus the optional `medkit_collected` flag. Choose your own state sequence and waypoints;
no completed policy is distributed. Grasping and contact forces are not required.

The actual saved **Student methods** are used: wheel kinematics and pose control
(Lesson 3), sectors and obstacle supervisor (4), arm model/control (5), frame
transformations and base positioning (6), and mission policy (7). Unfinished
methods raise errors and stop the robot; they are not replaced by references.
The supplied LiDAR and independent physical/arm plant verify measurements and
events. The policy chooses goals; the existing controllers generate commands.

The spatial geometry is the same as in Lesson 6: the mobile-base origin `O_b`
is at 0.15 m above ground, and `ARM_MOUNT = (0.15, 0, 0.20)` contains the
coordinates `^b O_m` of the manipulator-base origin in the mobile-base frame.
The two frames have the same orientation. Compose their 4 x 4 poses with
`arm.forward_pose(q)` to obtain the endpoint pose; its translation column is
`^w O_e`. Crate and switch targets are lifted to world points `(x_g, y_g, 0.35)`
before calling the Lesson 6 transformations. Only the first two local target
coordinates are passed to the arm controller, after checking the local height.

The mission includes the supplied LiDAR at 10 Hz. During `NAVIGATE`, its current
scan is passed to your `StudentSectors.summarize`, then to
`StudentObstacleSupervisor.command` and the pose controller. The desktop scene
shows green hit rays and dashed gray misses; the inspector shows sample time,
front/left/right minima and the obstacle-supervisor phase. The scan remains
available while the arm moves, while base commands stay zero during `REACH`.

Parameter changes affect these same objects. In particular, `BYPASS_DISTANCE`
in `lesson04/avoidance.py` sets `self.bypass_distance`, changing the intermediate
goal in `DETOUR`. Tuning it can improve controller performance, but the effect
depends on the scene and whether detours occur. Restart the terminal command
after saving (or use **Reload exercise** for GUI labs). `result.json` records
actual classes, parameters and call counts.

Common limits are 5 rad/s per wheel (radius 0.12 m, track 0.42 m), 1 rad/s per
arm joint, two 0.5 m links and a conservative base radius of 0.35 m. The endpoint
must remain within 0.05 m of each target with the base stationary for 0.20 s.
This mission interaction tolerance is distinct from the 0.01 m endpoint
tolerance used in the Lesson 6 exercise.
After the dwell, only the blocking crate slides 1.2 m left in 1.0 simulated
second to `(-0.12, 2.12)`. Its collision geometry and label follow the motion;
`crate_moved` is confirmed only when the slide finishes. Base and arm remain
still during the slide. Other crates remain obstacles. The visible switch is
at the arm height of 0.35 m. After its dwell it depresses 0.025 m and springs
back over 0.30 s, opening the door at full depression. These animations count
toward simulated mission time. Success requires
the base to cross the opening fully, then stop outside. Tune gains, thresholds
and routes while retaining these common limits and event conditions.

Submit **one recorded mission run** in a ZIP containing the entire
`robotics_sim/exercises/` folder, a `parametri.txt` file listing the actual
settings, a short PDF report (about 2–4 pages), and that run's `trajectory.csv`.
Keep the original exercise folder structure, including `lesson07/mission.py`
and the Student implementations from earlier lessons. `mission.py` alone
does not contain all the code executed by the mission. List authors, simulator
version, gains, thresholds, tolerances, waypoints, desired target distance,
time limit, simulation step, any random seed, and whether kit collection is enabled.
No README or run instructions are required; verification uses the course
simulator's standard workflow. `events.csv` and `result.json` are optional.
You may test freely during development; submit only the selected run and its
matching code and settings. Report its actual outcome, simulated time,
collision episodes and base path length, and include a trajectory or endpoint
error plot from the CSV. Discuss any failure explicitly. The rubric is
**mission completed: 50; completion time: 25; collisions
avoided: 15; path efficiency: 10**, totalling 100. Collecting the optional medical
kit and completing the escape earns **10 additional bonus points**, for a maximum
of **110**. State whether the submitted run includes the bonus detour;
its time and path metrics must include that part of the mission.

Use `REACH` with `target="medkit"` at the handle centre `(3.20, -2.35, 0.35)`, with the same
stationary-base and 0.20 s dwell conditions. Only the environment sets
`observation.medkit_collected` and emits `MEDKIT_COLLECTED`. The floor kit is
replaced by a smaller case rigidly attached to the robot's rear, following its
translation and heading. No grasping controller is required. Collection is
optional for `DONE`; `result.json` records `medkit_collected` and `bonus_points`,
awarding the bonus only after a completed escape. The teacher policy collects
it first, before moving the crate, passing north of the small floor obstacle
near the start. `COLLECT_MEDKIT = False` runs the main mission alone.
