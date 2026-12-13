"""Check arm geometry and closed-loop outcomes against independent expectations."""

import csv

import numpy as np
import pytest

from robotics_sim.exercise_checks import ExerciseChecks
from robotics_sim.exercises.lesson05 import control, kinematics
from robotics_sim.session import ActivitySession
from robotics_sim.sim.references.planar_arm import ReferenceArmController, ReferencePlanarArm


@pytest.mark.parametrize("q", [(0, 0), (0, np.pi/2), (.4, -.6)])
def test_spatial_arm_pose_has_full_rotation_and_translation(q):
    model = ReferencePlanarArm(l1=.7, l2=.4)
    T = model.forward_pose(q)
    angle = sum(q)
    c, s = np.cos(angle), np.sin(angle)
    assert T.shape == (4, 4)
    np.testing.assert_allclose(T[:3, :3], [[c, -s, 0], [s, c, 0], [0, 0, 1]], atol=1e-12)
    np.testing.assert_allclose(T[:3, 3], [.7*np.cos(q[0])+.4*c, .7*np.sin(q[0])+.4*s, 0], atol=1e-12)
    np.testing.assert_allclose(T[3], [0, 0, 0, 1])
    np.testing.assert_allclose(model.forward(q), T[:2, 3])


@pytest.mark.parametrize("J", [
    [[2, 1], [1, 3]],
    [[1, 2], [2, 4]],
    [[1, 0, 2], [0, 1, -1]],
    [[1, 0], [0, 1], [1, 1]],
])
def test_supplied_pseudoinverse_matches_damped_singular_values(J):
    J = np.asarray(J, dtype=float)
    damping = .05
    result = control.pseudoinverse(J, damping)
    U, singular_values, Vt = np.linalg.svd(J, full_matrices=False)
    expected = (Vt.T * (singular_values / (singular_values**2 + damping**2))) @ U.T
    assert result.shape == J.T.shape
    assert np.all(np.isfinite(result))
    np.testing.assert_allclose(result, expected, atol=1e-12)


@pytest.mark.parametrize("J,damping", [
    ([1, 2], .05),
    (np.empty((2, 0)), .05),
    ([[np.nan]], .05),
    (np.eye(2), 0),
    (np.eye(2), -.05),
    (np.eye(2), np.nan),
    (np.eye(2), np.inf),
])
def test_supplied_pseudoinverse_rejects_invalid_inputs(J, damping):
    with pytest.raises(ValueError):
        control.pseudoinverse(J, damping)


@pytest.mark.parametrize("model", ["reference", "student"])
@pytest.mark.parametrize("task", ["arm_forward", "arm_control"])
def test_arm_activities_use_settings_from_the_exercise_files(monkeypatch, model, task):
    for name, value in dict(L1=1.4, L2=.6, DEFAULT_INITIAL=(.4, -.2),
                            DEFAULT_TARGET=(.8, .7)).items():
        monkeypatch.setattr(kinematics, name, value)
    for name, value in dict(GAIN=.8, DAMPING=.12, MAX_SPEED=.3, EPS_POS=.02).items():
        monkeypatch.setattr(control, name, value)
    session = ActivitySession("5", task, exercise_model=model)
    try:
        lab = session.laboratory
        np.testing.assert_allclose(lab.q, kinematics.DEFAULT_INITIAL)
        np.testing.assert_allclose(lab.target_xy, kinematics.DEFAULT_TARGET)
        assert (lab.plant.l1, lab.plant.l2) == (kinematics.L1, kinematics.L2)
        assert (lab.model.l1, lab.model.l2) == (kinematics.L1, kinematics.L2)
        assert lab.controller.gain == control.GAIN
        assert lab.controller.damping == control.DAMPING
        assert lab.controller.max_speed == control.MAX_SPEED
        assert lab.eps_pos == control.EPS_POS
    finally:
        session.close()


@pytest.mark.parametrize("model", ["reference", "student"])
@pytest.mark.parametrize("already_arrived", [True, False])
def test_control_and_checks_use_configured_arrival_tolerance(monkeypatch, model, already_arrived):
    from unittest.mock import Mock

    initial = np.array([.2, .5])
    destination = initial if already_arrived else np.array([.25, .52])
    target = ReferencePlanarArm().forward(destination) + (.015, 0)
    monkeypatch.setattr(kinematics, "DEFAULT_INITIAL", tuple(initial))
    monkeypatch.setattr(kinematics, "DEFAULT_TARGET", tuple(target))
    monkeypatch.setattr(control, "EPS_POS", .02)
    session = ActivitySession("5", "arm_control", exercise_model=model, dt=.1)
    try:
        joint_velocities = Mock(return_value=(destination - initial) / session.dt)
        monkeypatch.setattr(session.laboratory.controller, "joint_velocities", joint_velocities)
        session.step(single=True)
        assert session.outcome == "DONE"
        assert session.laboratory.residual == pytest.approx(.015)
        assert session.laboratory.residual <= control.EPS_POS
        assert all(passed for _, passed in ExerciseChecks(session).evaluate())
        np.testing.assert_array_equal(session.laboratory.dq, (0, 0))
        assert joint_velocities.call_count == (0 if already_arrived else 1)
    finally:
        session.close()


def test_explicit_arm_target_overrides_the_exercise_default(monkeypatch):
    monkeypatch.setattr(kinematics, "DEFAULT_TARGET", (.5, .6))
    session = ActivitySession("5", "arm_control", goal=(.8, .9, 0))
    try:
        np.testing.assert_allclose(session.laboratory.target_xy, (.8, .9))
    finally:
        session.close()


def test_jacobian_matches_finite_differences_and_limits():
    model = ReferencePlanarArm()
    q = np.array([0.4, -0.6])
    delta = 1e-6
    numeric = np.column_stack([(model.forward(q + delta * basis) -
                                model.forward(q - delta * basis)) / (2 * delta)
                               for basis in np.eye(2)])
    np.testing.assert_allclose(model.jacobian(q), numeric, atol=1e-8)
    ctrl = ReferenceArmController(model, max_speed=0.2)
    assert np.max(np.abs(ctrl.joint_velocities(q, (-1, 1)))) <= 0.2 + 1e-12


@pytest.mark.parametrize("changes,status", [
    ({"target": (3, 0)}, "UNREACHABLE"),
    ({"initial": (0, 0), "target": (.5, 0), "duration": 0.1}, "TIMEOUT"),
])
def test_control_outcomes_and_final_zero_speed(tmp_path, changes, status):
    target = changes.get("target", kinematics.DEFAULT_TARGET)
    session = ActivitySession("5", "arm_control", goal=(*target, 0), dt=1 / 120,
                              duration=changes.get("duration", 10), exercise_model="reference")
    try:
        if "initial" in changes:
            session.laboratory.q = np.asarray(changes["initial"], dtype=float)
        session.start()
        while session.state == "Running":
            session.step()
        assert session.outcome == status
        path = tmp_path / "arm.csv"
        session.export_csv(path)
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        assert rows[-1]["outcome"] == status
        assert float(rows[-1]["q1_dot_rad_s"]) == float(rows[-1]["q2_dot_rad_s"]) == 0
        assert all(max(abs(float(row["q1_dot_rad_s"])), abs(float(row["q2_dot_rad_s"])))
                   <= session.laboratory.controller.max_speed + 1e-12 for row in rows)
    finally:
        session.close()
