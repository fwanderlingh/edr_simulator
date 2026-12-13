"""Public mission contract: real student hooks, parameters and independent events."""

from collections import Counter
import math
import numpy as np
import pybullet as bullet
import pytest

from robotics_sim import Pose
from robotics_sim.exercises.lesson03 import control
from robotics_sim.exercises.lesson04 import avoidance
from robotics_sim.exercises.lesson07 import activity
from robotics_sim.exercises.lesson07.mission import MissionCommand
from robotics_sim.robots.differential_drive import ReferenceDifferentialDrive
from robotics_sim.sim.escape_room import (Components, EscapeRoom, CRATE, SWITCH, MEDKIT, DEPOSIT,
    HOLD_TIME, CRATE_PUSH_DURATION, BUTTON_PUSH_DURATION, BUTTON_TRAVEL, MOUNT)
from robotics_sim.sim.references.avoidance import ReferenceSectors, ReferenceObstacleSupervisor
from robotics_sim.sim.references.control import ReferencePoseController
from robotics_sim.sim.references.mobile_geometry import ReferenceMobileGeometry
from robotics_sim.sim.references.planar_arm import ReferencePlanarArm


def test_student_mission_inherits_initialization_and_uses_module_settings(monkeypatch):
    from robotics_sim.exercises.lesson07 import mission
    from robotics_sim.exercises.lesson07._runtime import EscapeController
    assert mission.StudentEscapeController.__init__ is EscapeController.__init__
    monkeypatch.setattr(mission,'INITIAL_PHASE','PLAN')
    monkeypatch.setattr(mission,'REACH',.9)
    monkeypatch.setattr(mission,'WAYPOINTS',((1.,2.,.3),))
    monkeypatch.setattr(mission,'EXIT_WAYPOINTS',((3.1,4.,math.pi/2),))
    components=object()
    first=mission.StudentEscapeController(components)
    second=mission.StudentEscapeController(components)
    assert first.components is components and first.phase=='PLAN'
    assert first.reach==.9 and first.waypoints==mission.WAYPOINTS
    assert first.exit_waypoints==mission.EXIT_WAYPOINTS
    assert first.index==0 and first.goal is None
    first.index=1
    first.phase='NAVIGATE'
    assert second.index==0 and second.phase=='PLAN'


@pytest.fixture
def unfinished_policy(monkeypatch):
    from robotics_sim.exercises.lesson07 import mission

    def command(self, observation):
        raise NotImplementedError('Complete StudentEscapeController.command')

    monkeypatch.setattr(mission.StudentEscapeController, 'command', command)


class HoldPolicy:
    def __init__(self, components):
        self.phase = 'HOLD'

    def command(self, obs):
        return MissionCommand()


@pytest.mark.solution
@pytest.mark.parametrize('collect_medkit', [False, True])
def test_completed_mission_runs_in_the_normal_desktop_session(monkeypatch, collect_medkit):
    from robotics_sim.exercises.lesson07 import mission
    from robotics_sim.session import ActivitySession

    monkeypatch.setattr(mission, 'COLLECT_MEDKIT', collect_medkit)
    session = ActivitySession('7', 'escape_room_mission', duration=120)
    try:
        assert 'Medical kit' in [text for _, text in session.laboratory.labels]
        session.start()
        while session.state == 'Running':
            session.step()
        room = session.laboratory.room
        assert session.outcome == 'DONE' and room.collisions == 0
        expected = ['MEDKIT_COLLECTED'] if collect_medkit else []
        assert [event['event'] for event in room.events] == expected + [
            'CRATE_MOVED', 'SWITCH_ACTIVATED', 'ESCAPED']
        metadata = room.components.metadata()
        assert all(name.rsplit('.', 1)[-1].startswith('Student')
                   for name in metadata['implementations'].values())
        assert all(metadata['calls'][name] > 0 for name in (
            'supervisor.command', 'joint_velocities', 'choose_base_goal',
            'world_tip', 'target_in_arm'))
        assert room.robot.wheel_velocities == (0, 0)
        assert room.medkit_collected == collect_medkit
        assert room.bonus_points == (10 if collect_medkit else 0)
        assert ('Medkit collected' if collect_medkit else 'Medical kit') in [
            text for _, text in session.laboratory.labels]
        if collect_medkit:
            # The first leg clears the small marker at (-.35, -2.5) on its north side.
            passing = [row for row in room.rows if -.6 <= row[1] <= -.1 and row[4] == 'MEDKIT_APPROACH']
            assert passing and all(row[2] > -2.0 for row in passing)
    finally:
        session.close()


def test_unfinished_student_policy_raises_and_stops_without_fallback(unfinished_policy):
    with EscapeRoom() as room:
        with pytest.raises(NotImplementedError, match='StudentEscapeController.command'):
            room.step()
        assert room.outcome == 'ERROR'
        assert room.robot.wheel_velocities == (0,0)
        assert type(room.components.pose) is control.StudentPoseController
        assert type(room.components.supervisor) is avoidance.StudentObstacleSupervisor


def test_parameter_changes_reach_actual_supervisor_and_change_its_goal(monkeypatch):
    monkeypatch.setattr(avoidance.StudentSectors, 'summarize', ReferenceSectors.summarize)
    monkeypatch.setattr(avoidance.StudentObstacleSupervisor, 'command', ReferenceObstacleSupervisor.command)
    monkeypatch.setattr(control.StudentPoseController, 'wheel_command', ReferencePoseController.wheel_command)
    goals = []
    for distance in (.6,1.5):
        monkeypatch.setattr(avoidance, 'BYPASS_DISTANCE', distance)
        component = Components(factories=dict(wheels=ReferenceDifferentialDrive))
        with EscapeRoom(components=component, policy_factory=HoldPolicy) as room:
            lidar = room.sensors.lidar
            lidar.ranges = np.full(len(lidar.angles),.4)
            lidar.hits = np.ones(len(lidar.angles),dtype=bool)
            for _ in range(2):
                component.navigate(Pose(), (3,0,0), lidar)
            assert component.supervisor.bypass_distance == distance
            goals.append(component.supervisor.detour_goal)
            assert component.calls['supervisor.command'] == component.calls['summarize'] == 2
    assert not np.allclose(goals[0],goals[1])
    assert math.hypot(*goals[0][:2]) == pytest.approx(.6)
    assert math.hypot(*goals[1][:2]) == pytest.approx(1.5)


def test_all_navigation_methods_are_the_saved_student_methods(monkeypatch):
    from robotics_sim.exercises.lesson03.kinematics import StudentDifferentialDrive
    seen = Counter()

    def spy(cls, method, implementation):
        def invoke(self,*args,**kwargs):
            seen[method] += 1
            return implementation(self,*args,**kwargs)
        monkeypatch.setattr(cls,method,invoke)

    spy(avoidance.StudentSectors,'summarize',ReferenceSectors.summarize)
    spy(avoidance.StudentObstacleSupervisor,'command',ReferenceObstacleSupervisor.command)
    spy(control.StudentPoseController,'wheel_command',ReferencePoseController.wheel_command)
    spy(StudentDifferentialDrive,'inverse',ReferenceDifferentialDrive.inverse)
    spy(StudentDifferentialDrive,'forward',ReferenceDifferentialDrive.forward)
    with EscapeRoom(policy_factory=HoldPolicy) as room:
        component = room.components
        component.navigate(room.robot.pose(),(-2.5,-2.0,0),room.sensors.lidar)
        assert all(seen[key]>0 for key in ('summarize','command','wheel_command','inverse','forward'))


def position_tip(room, target):
    # Leave space for the crate to slide sideways in front of the chassis.
    room.q = np.array([math.pi / 2, -math.pi / 3])
    local = room.plant.forward_pose(room.q)[:3, 3]
    bullet.resetBasePositionAndOrientation(room.robot.body_id,
        (target[0]-MOUNT[0]-local[0],target[1]-MOUNT[1]-local[1],activity.BASE_HEIGHT),
        (0,0,0,1),physicsClientId=room.client)
    room.last_pose = room.robot.pose()


@pytest.mark.parametrize('dt', [1/240, 1/120])
def test_door_crate_and_switch_follow_measured_interactions(tmp_path, dt):
    class ReachPolicy(HoldPolicy):
        target = 'switch'
        def command(self,obs):
            return MissionCommand('REACH',target=self.target)

    components=Components(factories=dict(arm=ReferencePlanarArm, geometry=ReferenceMobileGeometry))
    with EscapeRoom(components=components,policy_factory=ReachPolicy,dt=dt) as room:
        ray=lambda:room.world.raycast([(3.1,3.3,.2)],[(3.1,3.8,.2)])[0][0]
        assert ray()==room.door
        position_tip(room,SWITCH)
        for _ in range(math.ceil(HOLD_TIME/room.sim.dt)+1):
            room.step()
        assert not room.door_open  # Reaching the switch before the crate is insufficient.
        room.policy.target='crate'
        position_tip(room,CRATE)
        for _ in range(math.ceil(HOLD_TIME/room.sim.dt)-1):
            room.step()
        assert not room.crate_moved
        room.step()
        assert room.crate_moving and not room.crate_moved and not room.door_open
        initial = np.array([bullet.getBasePositionAndOrientation(body,
            physicsClientId=room.client)[0] for body in room.blocking_crate])
        pose, joints = room.robot.pose(), room.q.copy()
        for _ in range(round(CRATE_PUSH_DURATION / (2 * dt))):
            room.step()
        midpoint = (np.asarray(CRATE) + DEPOSIT) / 2
        np.testing.assert_allclose(room.crate_position, midpoint, atol=1e-10)
        assert room.crate_moving and not room.crate_moved and room.events == []
        during = np.array([bullet.getBasePositionAndOrientation(body,
            physicsClientId=room.client)[0] for body in room.blocking_crate])
        np.testing.assert_allclose(during - initial,
            np.tile([midpoint[0] - CRATE[0], 0, 0], (len(initial), 1)), atol=1e-10)
        hit = room.world.raycast([(*midpoint, 1)], [(*midpoint, -.1)])[0][0]
        assert hit in room.blocking_crate
        np.testing.assert_allclose(room.robot.pose().position, pose.position, atol=1e-10)
        np.testing.assert_array_equal(room.q, joints)
        for _ in range(round(CRATE_PUSH_DURATION / (2 * dt))):
            room.step()
        assert room.crate_moved and not room.crate_moving and not room.door_open
        centre,_=bullet.getBasePositionAndOrientation(room.blocking_crate[0],physicsClientId=room.client)
        assert np.allclose(centre[:2],DEPOSIT)
        assert ray()==room.door
        room.policy.target='switch'
        position_tip(room,SWITCH)
        for _ in range(math.ceil(HOLD_TIME/room.sim.dt)):
            room.step()
        assert room.button_moving and not room.door_open and ray()==room.door
        rest = room.button_position
        for _ in range(round(BUTTON_PUSH_DURATION / (2 * dt)) - 1):
            room.step()
        assert not room.door_open
        room.step()
        assert room.door_open and room.button_moving and ray()==-1
        np.testing.assert_allclose(room.button_position,
            np.asarray(rest) + [0, BUTTON_TRAVEL, 0], atol=1e-10)
        for _ in range(round(BUTTON_PUSH_DURATION / (2 * dt))):
            room.step()
        assert not room.button_moving
        np.testing.assert_allclose(room.button_position, rest, atol=1e-10)
        assert [e['event'] for e in room.events]==['CRATE_MOVED','SWITCH_ACTIVATED']
        room.export(tmp_path)
        assert 'implementations' in (tmp_path/'result.json').read_text()
        assert all(len(row)==len(room.columns) for row in room.rows)
        assert room.outcome!='DONE'  # Events alone do not confirm an exit.


@pytest.mark.parametrize('dt', [1/240, 1/120])
def test_optional_medkit_requires_a_dwell_and_follows_the_rear_frame(dt):
    class CollectPolicy(HoldPolicy):
        def command(self, obs):
            return MissionCommand('REACH', target='medkit')

    components = Components(factories=dict(arm=ReferencePlanarArm, geometry=ReferenceMobileGeometry))
    with EscapeRoom(components=components, policy_factory=CollectPolicy, dt=dt) as room:
        position_tip(room, MEDKIT)
        for _ in range(round(HOLD_TIME / dt) - 1):
            room.step()
        assert not room.medkit_collected
        room.step()
        assert room.medkit_collected and not room.crate_moved and not room.door_open
        assert room.bonus_points == 0  # collection alone does not complete the escape
        assert [e['event'] for e in room.events] == ['MEDKIT_COLLECTED']
        assert set(room.medkit) <= room.world.hidden_visual_bodies
        assert not set(room.carried_medkit) & room.world.hidden_visual_bodies
        hit = room.world.raycast([(*MEDKIT, .8)], [(*MEDKIT, .05)])[0][0]
        assert hit not in room.medkit
        full = bullet.getVisualShapeData(room.medkit[0], physicsClientId=room.client)[0][3]
        small = bullet.getVisualShapeData(room.carried_medkit[0], physicsClientId=room.client)[0][3]
        np.testing.assert_allclose(small, np.asarray(full) * activity.MEDKIT_CARRY_SCALE)
        for yaw in (0., np.pi / 2, -1.2):
            bullet.resetBasePositionAndOrientation(room.robot.body_id, (-3, -2, activity.BASE_HEIGHT),
                bullet.getQuaternionFromEuler((0, 0, yaw)), physicsClientId=room.client)
            room._update_carried_medkit()
            transform = room.robot.pose().matrix() @ activity.MEDKIT_CARRY_POSE.matrix()
            for body, (center, _, _) in zip(room.carried_medkit,
                                           activity.medkit_parts(activity.MEDKIT_CARRY_SCALE)):
                position, orientation = bullet.getBasePositionAndOrientation(body, physicsClientId=room.client)
                np.testing.assert_allclose(position, (transform @ np.r_[center, 1])[:3], atol=1e-10)
                np.testing.assert_allclose(np.asarray(bullet.getMatrixFromQuaternion(orientation)).reshape(3, 3),
                                           transform[:3, :3], atol=1e-10)
                assert bullet.getClosestPoints(room.robot.body_id, body, 1,
                                               physicsClientId=room.client) == ()
        room.outcome = 'DONE'
        assert room.result()['bonus_points'] == 10
        room._interactions()
        assert len(room.events) == 1


def test_stop_policy_times_out_without_success_or_drift():
    with EscapeRoom(policy_factory=HoldPolicy,duration=.02,dt=.01) as room:
        initial=room.robot.pose()
        while room.outcome=='RUNNING':
            room.step()
        assert room.outcome=='TIMEOUT' and room.path==0 and room.robot.pose()==initial


def test_desktop_mission_session_uses_one_world_and_one_physics_clock(monkeypatch,tmp_path):
    from robotics_sim.exercises.lesson07 import mission
    from robotics_sim.session import ActivitySession
    monkeypatch.setattr(mission,'StudentEscapeController',HoldPolicy)
    session=ActivitySession('7','escape_room_mission',duration=.02,dt=.01)
    try:
        room=session.laboratory.room
        assert room.world is session.world and room.sim is session.sim
        session.step(single=True)
        assert session.sim.steps==1 and session.sim.time==.01 and session.state=='Paused'
        session.start()
        session.step()
        assert session.state=='Completed' and session.outcome=='TIMEOUT'
        assert session.sim.steps==2 and len(session.samples)==2
        assert all(len(row)==len(session.columns) for row in session.samples)
        session.export_csv(tmp_path/'mission.csv')
        assert (tmp_path/'mission'/'result.json').exists()
        from robotics_sim.experiment_data import capture_experiment
        from robotics_sim.experiment_plots import create_experiment_figure
        assert len(create_experiment_figure(capture_experiment(session)).axes)==4
    finally:
        session.close()


def test_desktop_mission_runs_the_student_policy_without_an_example_mode(unfinished_policy):
    from robotics_sim.session import ActivitySession, TASKS
    session=ActivitySession('7','escape_room_mission')
    try:
        assert not any('example' in task for task in TASKS['7'])
        with pytest.raises(NotImplementedError,match='StudentEscapeController.command'):
            session.step(single=True)
        assert session.laboratory.outcome=='ERROR'
        assert session.robot.wheel_velocities==(0,0)
    finally:
        session.close()
