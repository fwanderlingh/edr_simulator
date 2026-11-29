"""Mobile-arm integration: independent geometry, sequential motion and export."""

import math
import numpy as np
import pytest

from robotics_sim import Pose
from robotics_sim.session import ActivitySession, LESSONS, TASKS
from robotics_sim.exercise_checks import ExerciseChecks
from robotics_sim.exercises.lesson06 import coordination
from robotics_sim.exercise_reload import LESSON_MODULES
from robotics_sim.sim.references.mobile_geometry import ReferenceMobileGeometry


def test_rotated_mount_and_target_have_known_coordinates():
    model = ReferenceMobileGeometry()
    pose = Pose(x=1, y=2, yaw=math.pi / 2)
    assert np.allclose(model.world_tip(pose, np.array([.5, .2]), np.array([.15, 0])), [.8, 2.65])
    assert np.allclose(model.target_in_arm(pose, np.array([.8, 2.65]), np.array([.15, 0])), [.5, .2])


@pytest.mark.parametrize("start,target,mount", [
    ((0, 0, 0), (2, 1), (.15, 0)),
    ((0, 0, math.pi / 2), (-1.5, -.5), (.1, .1)),
])
def test_reference_positions_base_then_reaches_without_moving_base(monkeypatch, tmp_path, start, target, mount):
    monkeypatch.setattr(coordination, "START", start)
    monkeypatch.setattr(coordination, "TARGET", target)
    monkeypatch.setattr(coordination, "MOUNT", mount)
    session = ActivitySession("6", duration=30, dt=1 / 120)
    try:
        lab = session.laboratory
        initial_q = lab.q.copy()
        arm_pose = None
        session.start()
        while session.state == "Running":
            phase = lab.phase
            session.step()
            if phase == "POSITION_BASE":
                assert np.array_equal(lab.q, initial_q)
            if lab.phase == "MOVE_ARM":
                pose = session.robot.pose()
                if arm_pose is None:
                    arm_pose = pose
                assert math.hypot(pose.x - arm_pose.x, pose.y - arm_pose.y) < 1e-8
        assert arm_pose is not None
        assert session.outcome == "DONE" and lab.residual <= lab.eps_pos
        assert all(ok for _, ok in ExerciseChecks(session).evaluate())
        session.export_csv(tmp_path / "mobile.csv")
        assert all(len(row) == len(session.columns) for row in session.samples)
        assert "reach_m" in (tmp_path / "mobile.csv").read_text()
        from robotics_sim.experiment_data import capture_experiment
        from robotics_sim.experiment_plots import create_experiment_figure
        figure = create_experiment_figure(capture_experiment(session))
        assert len(figure.axes) == 4
        assert "Endpoint error" in figure.axes[1].get_title()
    finally:
        session.close()


def test_student_opens_before_evaluation_and_reload_stays_registered():
    assert "exercises.lesson06.gui" in LESSON_MODULES["6"]
    session = ActivitySession("6", exercise_model="student")
    try:
        assert session.state == "Ready" and not session.laboratory.evaluated
        with pytest.raises(NotImplementedError):
            session.step(single=True)
    finally:
        session.close()
    assert "7" in LESSONS and "8" not in LESSONS
    assert "escape_room_preview" in TASKS["7"]


def test_short_run_reports_timeout():
    session = ActivitySession("6", duration=.02, dt=.01)
    try:
        session.start()
        while session.state == "Running":
            session.step()
        assert session.outcome == "TIMEOUT"
        assert session.robot.wheel_velocities == (0, 0)
    finally:
        session.close()


def test_student_mode_calls_completed_pose_arm_and_geometry_methods(monkeypatch):
    from collections import Counter
    from robotics_sim.exercises.lesson03.control import StudentPoseController
    from robotics_sim.sim.references.control import ReferencePoseController
    from robotics_sim.exercises.lesson05.kinematics import StudentPlanarArm
    from robotics_sim.exercises.lesson05.control import StudentArmController
    from robotics_sim.sim.references.planar_arm import ReferencePlanarArm, ReferenceArmController

    seen = Counter()
    for cls,method,implementation in (
        (StudentPoseController,'wheel_command',ReferencePoseController.wheel_command),
        (StudentPlanarArm,'forward',ReferencePlanarArm.forward),
        (StudentPlanarArm,'jacobian',ReferencePlanarArm.jacobian),
        (StudentArmController,'joint_velocities',ReferenceArmController.joint_velocities),
        *((coordination.StudentMobileGeometry,name,getattr(ReferenceMobileGeometry,name))
          for name in ('world_tip','target_in_arm','choose_base_goal')),
    ):
        def wrapped(self,*args,_method=method,_implementation=implementation,**kwargs):
            seen[_method] += 1
            return _implementation(self,*args,**kwargs)
        monkeypatch.setattr(cls,method,wrapped)
    session=ActivitySession('6',exercise_model='student',duration=30,dt=1/120)
    try:
        session.start()
        while session.state=='Running':
            session.step()
        assert session.outcome=='DONE'
        assert all(seen[name]>0 for name in ('wheel_command','forward','jacobian','joint_velocities',
                                           'world_tip','target_in_arm','choose_base_goal'))
    finally:
        session.close()


def test_incorrect_student_frame_cannot_report_success(monkeypatch):
    from robotics_sim.exercises.lesson05.kinematics import StudentPlanarArm
    from robotics_sim.sim.references.planar_arm import ReferencePlanarArm
    monkeypatch.setattr(StudentPlanarArm, 'forward', ReferencePlanarArm.forward)
    monkeypatch.setattr(coordination.StudentMobileGeometry, "world_tip", lambda *args: np.zeros(2))
    monkeypatch.setattr(coordination.StudentMobileGeometry, "target_in_arm", ReferenceMobileGeometry.target_in_arm)
    session = ActivitySession("6", exercise_model="student")
    try:
        session.step(single=True)
        assert session.outcome == "CHECK" and session.state == "Completed"
        assert session.robot.wheel_velocities == (0, 0)
    finally:
        session.close()
