"""Supplied mission physics and verification, without a route or state policy.

Student code is called directly. NotImplementedError and invalid output are
reported, never replaced with a reference controller. The plant and verifier
remain independent of the student's kinematic predictions.
"""

from collections import Counter
from dataclasses import dataclass
import csv
import json
import math
from pathlib import Path

import numpy as np
import pybullet as bullet

from robotics_sim import Pose, World, Simulator
from robotics_sim.geometry.rotations import matrix_to_quaternion
from robotics_sim.exercises.lesson03._control_runtime import controller_parameters
from robotics_sim.exercises.lesson04._runtime import supervisor_parameters
from robotics_sim.exercises.lesson04.sensors.suite import SensorSuite
from robotics_sim.exercises.lesson05.gui import finite_vector
from robotics_sim.sim.references.planar_arm import ReferencePlanarArm
from robotics_sim.sim.references.mobile_geometry import ReferenceMobileGeometry
from robotics_sim.exercises.lesson07 import activity, mission


# Common challenge rules. Tuning gains and thresholds must respect these limits.
CRATE = activity.CRATE_TARGET
SWITCH = activity.SWITCH_TARGET
MEDKIT = activity.MEDKIT_TARGET
DEPOSIT = activity.CRATE_DEPOSIT
MOUNT = activity.ARM_MOUNT
HEIGHT = activity.ARM_HEIGHT
BASE_RADIUS = 0.35  # conservative footprint, including decorative wheels
WHEEL_LIMIT = 5.0
JOINT_LIMIT = 1.0
TIP_TOLERANCE = 0.05
HOLD_TIME = 0.20
CRATE_PUSH_DURATION = 1.0  # simulated seconds, after the interaction dwell
BUTTON_PUSH_DURATION = 0.30  # depress, then release [simulated seconds]
BUTTON_TRAVEL = 0.025  # inward along world y [m]


@dataclass(frozen=True)
class Observation:
    time: float
    pose: Pose
    base_arrived: bool
    crate_moved: bool
    door_open: bool
    outside: bool
    medkit_collected: bool = False


class Components:
    """Real exercise objects; optional factories support explicit instructor comparisons."""
    def __init__(self, *, factories=None, pose_options=None, avoidance_options=None, arm_options=None):
        from robotics_sim.exercises.lesson03.control import StudentPoseController
        from robotics_sim.exercises.lesson03.kinematics import StudentDifferentialDrive
        from robotics_sim.exercises.lesson04.avoidance import StudentSectors, StudentObstacleSupervisor
        from robotics_sim.exercises.lesson05.kinematics import StudentPlanarArm
        from robotics_sim.exercises.lesson05.control import StudentArmController
        from robotics_sim.exercises.lesson06.coordination import StudentMobileGeometry

        classes = dict(pose=StudentPoseController, wheels=StudentDifferentialDrive,
                       sectors=StudentSectors, supervisor=StudentObstacleSupervisor,
                       arm=StudentPlanarArm, arm_control=StudentArmController,
                       geometry=StudentMobileGeometry)
        classes.update(factories or {})
        self.pose_options = controller_parameters() | (pose_options or {})
        self.avoidance_options = supervisor_parameters() | (avoidance_options or {})
        self.pose = classes['pose'](**self.pose_options)
        self.wheels = classes['wheels']()
        self.sectors = classes['sectors']()
        self.supervisor = classes['supervisor'](pose_controller=self.pose, **self.avoidance_options)
        self.arm = classes['arm'](l1=0.5, l2=0.5)
        self.arm_control = classes['arm_control'](self.arm, **(arm_options or {}))
        self.geometry = classes['geometry']()
        self.calls = Counter()
        self.active_goal = None
        self.latest_sectors = None

    def base_goal(self, pose, target, reach=0.78):
        self.calls['choose_base_goal'] += 1
        spatial_target = np.array([*target, HEIGHT])
        return tuple(finite_vector(self.geometry.choose_base_goal(pose, spatial_target, MOUNT, reach), 3, 'Base goal'))

    def navigate(self, pose, goal, lidar):
        goal = tuple(finite_vector(goal, 3, 'Navigation goal'))
        if goal != self.active_goal:
            self.supervisor.phase = 'GO'
            self.supervisor.detour_goal = None
            self.supervisor.advance_allowed = False
            self.supervisor.reset_goal_controller()
            self.active_goal = goal
        self.calls['summarize'] += 1
        sectors = self.sectors.summarize(lidar.angles, lidar.scan(), lidar.hits, lidar.max_range)
        self.latest_sectors = sectors
        self.calls['supervisor.command'] += 1
        command = finite_vector(self.supervisor.command(pose, goal, sectors), 2, 'Base command')
        if self.supervisor.phase == 'DETOUR':
            self.calls['detour_steps'] += 1
        self.calls['inverse'] += 1
        wheels = finite_vector(self.wheels.inverse(*command), 2, 'Wheel command')
        self.calls['forward'] += 1
        # Evaluate the student's forward map as well; the independent plant uses
        # the returned wheels, not the student's predicted body velocity.
        predicted = finite_vector(self.wheels.forward(*wheels), 2, 'Predicted body velocity')
        if np.max(np.abs(predicted - command)) > 1e-6:
            raise ValueError('Wheel forward/inverse disagree on the applied command.')
        return wheels

    def metadata(self):
        objects = dict(pose=self.pose, wheels=self.wheels, sectors=self.sectors,
                       supervisor=self.supervisor, arm=self.arm,
                       arm_control=self.arm_control, geometry=self.geometry)
        return dict(implementations={k: f'{type(v).__module__}.{type(v).__name__}' for k,v in objects.items()},
                    pose_parameters=self.pose_options, avoidance_parameters=self.avoidance_options,
                    arm_parameters=dict(gain=self.arm_control.gain, damping=self.arm_control.damping,
                                        max_speed=self.arm_control.max_speed), calls=dict(self.calls))


class EscapeRoom:
    """Own scene, independent arm plant, interaction events and outcome metrics."""
    columns = ('time_s', 'x_m', 'y_m', 'yaw_rad', 'phase', 'action', 'q1_rad', 'q2_rad',
               'tip_x_m', 'tip_y_m', 'left_rad_s', 'right_rad_s', 'path_m', 'collisions',
               'crate_moved', 'door_open', 'medkit_collected', 'outcome')

    def __init__(self, *, dt=1/240, duration=120, gui=False, components=None, policy_factory=None, world=None):
        if not math.isfinite(duration) or duration <= 0 or dt > 1/60:
            raise ValueError('Use a positive duration and dt <= 1/60 s.')
        if world is not None and not math.isclose(world.physics.dt,dt):
            raise ValueError('The supplied world must use the mission timestep.')
        self._owns_world = world is None
        self.world = world if world is not None else World(gui=gui, dt=dt)
        try:
            self.robot = activity.setup(self.world,display_arm=False)
            self.client = self.world.physics.client
            self.blocking_crate = self.world.preview_groups['crates'][:3]
            self.button = self.world.preview_groups['switch'][-1]
            self.medkit = self.world.preview_groups['medical_station']
            self.carried_medkit = activity.add_medkit(self.world, Pose(x=50, z=-10),
                scale=activity.MEDKIT_CARRY_SCALE, collision=False)
            self.world.hidden_visual_bodies = set(self.carried_medkit)
            self.world.dynamic_visual_bodies += (*self.blocking_crate, self.button,
                                                 *self.medkit, *self.carried_medkit)
            self.door = self.world.add_box(Pose(x=sum(activity.EXIT_X)/2, y=3.59, z=.65),
                                           size=(1.5, .18, 1.3), color=activity.RED)
            self.components = components or Components()
            self.policy = (policy_factory or mission.StudentEscapeController)(self.components)
            self.plant = ReferencePlanarArm(*activity.ARM_LINKS)
            self.truth = ReferenceMobileGeometry()
            self.q = np.array(activity.ARM_INITIAL)
            self.sensors = SensorSuite(self.robot, 'ideal', dt, motion_sensors=False)
            self.sim = Simulator(self.world, self.robot, update=self._command)
        except Exception:
            if self._owns_world:
                self.world.close()
            raise
        self.duration = duration
        self.crate_moved = self.door_open = self.crossed = False
        self.medkit_collected = False
        self._crate_push_start = None
        self._crate_start_poses = ()
        self._button_push_start = None
        self._button_rest_pose = None
        self.base_arrived = False
        self.outcome = 'RUNNING'
        self.rows, self.events = [], []
        self.path = self.collisions = 0
        self.last_pose = self.robot.pose()
        self.contacts = set()
        self.hold = 0.0
        self.last_interaction = None
        self.request = mission.MissionCommand()
        self.visual_ids = []
        self.body_groups = {body: name for name, bodies in self.world.preview_groups.items() for body in bodies}
        self.body_groups.update({b: 'blocking_crate' for b in self.blocking_crate})
        self.body_groups[self.door] = 'door'
        if gui:
            bullet.resetDebugVisualizerCamera(14, 32, -58, (0, .2, .1), physicsClientId=self.client)

    def _translate(self, body, delta):
        position, orientation = bullet.getBasePositionAndOrientation(body, physicsClientId=self.client)
        bullet.resetBasePositionAndOrientation(body, np.asarray(position) + delta, orientation, physicsClientId=self.client)

    @property
    def tip_xyz(self):
        return self.truth.world_tip(self.robot.pose(), self.plant.forward_pose(self.q)[:3, 3], MOUNT)

    @property
    def tip(self):
        """Horizontal coordinates used by the mission's fixed-height interactions."""
        return self.tip_xyz[:2]

    @property
    def crate_moving(self):
        return self._crate_push_start is not None

    @property
    def crate_push_progress(self):
        if self.crate_moved:
            return 1.0
        if not self.crate_moving:
            return 0.0
        return min(1.0, max(0.0, (self.sim.time - self._crate_push_start) / CRATE_PUSH_DURATION))

    @property
    def crate_position(self):
        position, _ = bullet.getBasePositionAndOrientation(self.blocking_crate[0],
                                                          physicsClientId=self.client)
        return position[:2]

    @property
    def button_moving(self):
        return self._button_push_start is not None

    @property
    def button_position(self):
        position, _ = bullet.getBasePositionAndOrientation(self.button, physicsClientId=self.client)
        return position

    @property
    def medkit_position(self):
        body = self.carried_medkit[0] if self.medkit_collected else self.medkit[0]
        return bullet.getBasePositionAndOrientation(body, physicsClientId=self.client)[0]

    @property
    def bonus_points(self):
        return activity.MEDKIT_BONUS_POINTS if self.medkit_collected and self.outcome == 'DONE' else 0

    def _command(self, robot, time, dt):
        pose = robot.pose()
        outside = (self.crossed and pose.y >= 3.5+BASE_RADIUS
                   and 2.35+BASE_RADIUS <= pose.x <= 3.85-BASE_RADIUS)
        obs = Observation(time, pose, self.base_arrived, self.crate_moved, self.door_open,
                          outside, self.medkit_collected)
        self.request = self.policy.command(obs)
        if not isinstance(self.request, mission.MissionCommand):
            raise ValueError('command must return MissionCommand.')
        action = self.request.action
        if action not in ('NAVIGATE', 'REACH', 'STOP'):
            raise ValueError('Choose NAVIGATE, REACH or STOP.')
        if self.crate_moving or self.button_moving:
            robot.set_velocity()
            self.base_arrived = False
            return
        if action == 'NAVIGATE':
            wheels = self.components.navigate(obs.pose, self.request.goal, self.sensors.lidar)
            if np.max(np.abs(wheels)) > WHEEL_LIMIT + 1e-9:
                self.outcome = 'WHEEL_LIMIT'
                robot.set_velocity()
                return
            robot.set_wheel_velocities(*wheels)
            self.base_arrived = self.components.supervisor.phase == 'DONE'
        elif action in ('REACH', 'STOP'):
            robot.set_velocity()
            self.base_arrived = False
            if action == 'REACH':
                self._arm_step(obs.pose, dt)

    def _arm_step(self, pose, dt):
        targets = dict(crate=CRATE, switch=SWITCH, medkit=MEDKIT)
        if self.request.target not in targets:
            raise ValueError('REACH target must be crate, switch or medkit.')
        target = np.array([*targets[self.request.target], HEIGHT])
        model = self.components
        model.calls['arm.forward'] += 1
        prediction = finite_vector(model.arm.forward(self.q), 2, 'Arm endpoint')
        spatial_prediction = model.arm.forward_pose(self.q)[:3, 3]
        model.calls['world_tip'] += 1
        world_prediction = finite_vector(model.geometry.world_tip(pose, spatial_prediction, MOUNT), 3, 'World endpoint')
        model.calls['target_in_arm'] += 1
        local = finite_vector(model.geometry.target_in_arm(pose, target, MOUNT), 3, 'Arm target')
        if (np.linalg.norm(world_prediction - self.tip_xyz) > 1e-6 or
                np.linalg.norm(prediction - spatial_prediction[:2]) > 1e-6 or
                np.linalg.norm(local - self.truth.target_in_arm(pose, target, MOUNT)) > 1e-6):
            self.outcome = 'CHECK'
            return
        if abs(local[2]) > 1e-6 or not 0 <= np.linalg.norm(local[:2]) <= 1.0:
            self.outcome = 'UNREACHABLE'
            return
        if np.linalg.norm(self.tip_xyz - target) <= TIP_TOLERANCE:
            return
        model.calls['joint_velocities'] += 1
        dq = finite_vector(model.arm_control.joint_velocities(self.q, local[:2]), 2, 'Joint speeds')
        candidate = self.q + dt*dq
        if np.max(np.abs(dq)) > JOINT_LIMIT + 1e-9:
            self.outcome = 'JOINT_SPEED_LIMIT'
        elif np.any(np.abs(candidate) > math.pi):
            self.outcome = 'JOINT_LIMIT'
        else:
            self.q = candidate

    def _interactions(self):
        if self.crate_moving or self.button_moving:
            return
        target = self.request.target if self.request.action == 'REACH' else None
        expected = 'switch' if self.crate_moved else 'crate'
        linear, angular = self.robot.measured_velocity()
        stationary = math.hypot(*linear[:2]) <= .01 and abs(angular[2]) <= .02
        medkit_request = target == 'medkit'
        if medkit_request:
            available, point = not self.medkit_collected, MEDKIT
        else:
            available = target == expected and not self.door_open
            point = CRATE if expected == 'crate' else SWITCH
        valid = (available and stationary and
                 np.linalg.norm(self.tip_xyz - (*point, HEIGHT)) <= TIP_TOLERANCE)
        self.hold = self.hold + self.sim.dt if valid and target == self.last_interaction else (self.sim.dt if valid else 0)
        self.last_interaction = target
        if self.hold + 1e-12 < HOLD_TIME:
            return
        if medkit_request:
            self.medkit_collected = True
            self.world.hidden_visual_bodies.update(self.medkit)
            self.world.hidden_visual_bodies.difference_update(self.carried_medkit)
            for body in self.medkit:
                bullet.resetBasePositionAndOrientation(body, (50, 0, -10), (0, 0, 0, 1),
                                                       physicsClientId=self.client)
            self._update_carried_medkit()
            self.events.append(dict(time_s=self.sim.time, event='MEDKIT_COLLECTED',
                                    tip_x_m=float(self.tip[0]), tip_y_m=float(self.tip[1])))
            self.sensors.capture(self.sim.time)
            self.hold = 0
            self.last_interaction = None
            return
        if expected == 'crate':
            self._crate_start_poses = tuple(bullet.getBasePositionAndOrientation(body,
                physicsClientId=self.client) for body in self.blocking_crate)
            self._crate_push_start = self.sim.time
            self.hold = 0
            self.last_interaction = None
            return
        self._button_rest_pose = bullet.getBasePositionAndOrientation(self.button,
                                                                     physicsClientId=self.client)
        self._button_push_start = self.sim.time
        self.hold = 0
        self.last_interaction = None

    def _advance_crate(self):
        if not self.crate_moving:
            return
        finished = self.sim.time - self._crate_push_start + 1e-12 >= CRATE_PUSH_DURATION
        progress = 1.0 if finished else self.crate_push_progress
        eased = progress * progress * (3 - 2 * progress)
        delta = eased * np.array([DEPOSIT[0] - CRATE[0], DEPOSIT[1] - CRATE[1], 0])
        for body, (position, orientation) in zip(self.blocking_crate, self._crate_start_poses):
            bullet.resetBasePositionAndOrientation(body, np.asarray(position) + delta,
                orientation, physicsClientId=self.client)
        if finished:
            self._crate_push_start = None
            self.crate_moved = True
            self.events.append(dict(time_s=self.sim.time, event='CRATE_MOVED',
                                    tip_x_m=float(self.tip[0]), tip_y_m=float(self.tip[1])))
            self.sensors.capture(self.sim.time)

    def _advance_button(self):
        if not self.button_moving:
            return
        elapsed = self.sim.time - self._button_push_start
        finished = elapsed + 1e-12 >= BUTTON_PUSH_DURATION
        progress = 1.0 if finished else min(1.0, elapsed / BUTTON_PUSH_DURATION)
        depth = 0.0 if finished else BUTTON_TRAVEL * math.sin(math.pi * progress) ** 2
        position, orientation = self._button_rest_pose
        bullet.resetBasePositionAndOrientation(self.button, np.asarray(position) + (0, depth, 0),
                                               orientation, physicsClientId=self.client)
        if not self.door_open and elapsed + 1e-12 >= BUTTON_PUSH_DURATION / 2:
            self._translate(self.door, (0, 0, 2))
            self.door_open = True
            self.events.append(dict(time_s=self.sim.time, event='SWITCH_ACTIVATED',
                                    tip_x_m=float(self.tip[0]), tip_y_m=float(self.tip[1])))
            self.sensors.capture(self.sim.time)
        if finished:
            self._button_push_start = None

    def _update_carried_medkit(self):
        if not self.medkit_collected:
            return
        # Rigid attachment: world -> mobile base -> rear carrier -> kit parts.
        T_w_k = self.robot.pose().matrix() @ activity.MEDKIT_CARRY_POSE.matrix()
        orientation = matrix_to_quaternion(T_w_k[:3, :3])
        for body, (center, _, _) in zip(self.carried_medkit,
                                        activity.medkit_parts(activity.MEDKIT_CARRY_SCALE)):
            position = T_w_k[:3, :3] @ center + T_w_k[:3, 3]
            bullet.resetBasePositionAndOrientation(body, position, orientation,
                                                   physicsClientId=self.client)

    def step(self):
        if self.outcome != 'RUNNING':
            return
        try:
            self.sim.step()
            pose = self.robot.pose()
            self.path += math.hypot(pose.x-self.last_pose.x, pose.y-self.last_pose.y)
            self._advance_crate()
            self._advance_button()
            self._interactions()
            self._update_carried_medkit()
            contacts = {self.body_groups[c[2]] for c in bullet.getContactPoints(
                bodyA=self.robot.body_id, physicsClientId=self.client) if c[2] in self.body_groups}
            self.collisions += len(contacts-self.contacts)
            self.contacts = contacts
            if abs(pose.y-3.5) <= BASE_RADIUS and not 2.35+BASE_RADIUS <= pose.x <= 3.85-BASE_RADIUS:
                # A partial approach near the wall is not a completed crossing.
                self.crossed = False
            elif self.last_pose.y <= 3.5 < pose.y and self.door_open:
                self.crossed = True
            linear, angular = self.robot.measured_velocity()
            stationary = math.hypot(*linear[:2]) <= .01 and abs(angular[2]) <= .02
            if (self.crossed and self.crate_moved and self.door_open and pose.y >= 3.5+BASE_RADIUS
                    and 2.35+BASE_RADIUS <= pose.x <= 3.85-BASE_RADIUS
                    and self.request.action == 'STOP' and stationary):
                self.outcome = 'DONE'
                self.events.append(dict(time_s=self.sim.time, event='ESCAPED', tip_x_m=float(self.tip[0]), tip_y_m=float(self.tip[1])))
            if self.outcome == 'RUNNING' and self.sim.time >= self.duration-1e-12:
                self.outcome = 'TIMEOUT'
            self.sensors.advance(self.sim.time, self.sim.steps, self.sim.dt)
            self.last_pose = pose
            self.rows.append((self.sim.time, pose.x, pose.y, pose.yaw, self.policy.phase, self.request.action,
                              *self.q, *self.tip, *self.robot.wheel_velocities, self.path, self.collisions,
                              int(self.crate_moved), int(self.door_open),
                              int(self.medkit_collected), self.outcome))
            if self.world.physics.gui:
                self._draw_arm()
        except Exception:
            self.outcome = 'ERROR'
            self.sim.stop()
            raise
        if self.outcome != 'RUNNING':
            self.sim.stop()

    def _draw_arm(self):
        points = activity.arm_points(self.robot.pose(), self.q, self.plant)
        for i,(a,b) in enumerate(zip(points, points[1:])):
            previous = self.visual_ids[i] if i < len(self.visual_ids) else -1
            item = bullet.addUserDebugLine(a, b, (.05,.7,.65), 6,
                                           replaceItemUniqueId=previous, physicsClientId=self.client)
            if i >= len(self.visual_ids):
                self.visual_ids.append(item)

    def result(self):
        return dict(outcome=self.outcome, time_s=self.sim.time, path_m=self.path, collisions=self.collisions,
                    crate_moved=self.crate_moved, door_open=self.door_open, dt=self.sim.dt,
                    medkit_collected=self.medkit_collected,
                    bonus_points=self.bonus_points,
                    duration_s=self.duration, limits=dict(wheel_rad_s=WHEEL_LIMIT, joint_rad_s=JOINT_LIMIT),
                    crate_push_duration_s=CRATE_PUSH_DURATION,
                    button_push_duration_s=BUTTON_PUSH_DURATION,
                    events=self.events, components=self.components.metadata())

    def export(self, directory):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        for name, columns, rows in [('trajectory.csv',self.columns,self.rows),
                                     ('events.csv',('time_s','event','tip_x_m','tip_y_m'),
                                      [tuple(e[k] for k in ('time_s','event','tip_x_m','tip_y_m')) for e in self.events])]:
            with (directory/name).open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(columns)
                writer.writerows(rows)
        (directory/'result.json').write_text(json.dumps(self.result(), indent=2), encoding='utf-8')

    def close(self):
        if self._owns_world:
            self.world.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
