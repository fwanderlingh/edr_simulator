"""Check viewport geometry without requiring a Tk display."""

from unittest.mock import Mock

import numpy as np
import pytest

from robotics_sim.app import SimulatorApp
from robotics_sim.session import ActivitySession
from robotics_sim.sim.camera import Camera


def draw_arm(camera, chain):
    app = SimulatorApp.__new__(SimulatorApp)
    app.camera, app.canvas = camera, Mock()
    app._draw_arm(chain, "#087f83")
    return app.canvas


def test_long_trails_use_connected_paths_without_bridging_clipped_points():
    camera = Camera()
    camera.prepare(1000, 700)
    forward, right = -camera.view[2, :3], camera.view[0, :3]
    first = [camera.eye + 2 * forward + offset * right for offset in np.linspace(-.5, 0, 100)]
    second = [camera.eye + 3 * forward + offset * right for offset in np.linspace(0, .5, 100)]
    points = first + [camera.eye - forward] + second
    app = SimulatorApp.__new__(SimulatorApp)
    app.camera, app.canvas = camera, Mock()
    app._polyline(points, '#b5660b')
    calls = app.canvas.create_line.call_args_list
    assert len(calls) == 2
    for call, visible in zip(calls, (first, second)):
        assert call.args == pytest.approx(np.asarray([camera.project(p) for p in visible]).ravel())


@pytest.mark.parametrize("lesson,task", [
    ("5", "arm_forward"), ("6", "mobile_arm"), ("7", "escape_room_mission"),
])
def test_zoom_scales_arm_thickness_and_joints_with_the_scene(lesson, task):
    session = ActivitySession(lesson, task)
    try:
        chain = session.laboratory.points
        camera = Camera()
        camera.target = tuple(chain.mean(axis=0))
        camera.prepare(1000, 700)
        before = draw_arm(camera, chain)
        camera.zoom(6)
        camera.prepare(1000, 700)
        after = draw_arm(camera, chain)
        assert len(before.create_line.call_args_list) == len(after.create_line.call_args_list) == 4
        assert len(before.create_oval.call_args_list) == len(after.create_oval.call_args_list) == 3
        for old, new in zip(before.create_line.call_args_list, after.create_line.call_args_list):
            assert new.kwargs["width"] > 1.5 * old.kwargs["width"]
        for old, new in zip(before.create_oval.call_args_list, after.create_oval.call_args_list):
            assert new.args[2] - new.args[0] > 1.5 * (old.args[2] - old.args[0])
            assert new.kwargs["width"] > 1.5 * old.kwargs["width"]
    finally:
        session.close()


def test_resizing_scales_link_lengths_thickness_and_joint_diameters_together():
    chain = np.array([(0, 0, .2), (1, 0, .2), (1, 1, .2)])
    camera = Camera()
    camera.prepare(800, 600)
    before = draw_arm(camera, chain)
    camera.prepare(1600, 1200)
    after = draw_arm(camera, chain)
    for method in ("create_line", "create_oval"):
        for old, new in zip(getattr(before, method).call_args_list, getattr(after, method).call_args_list):
            assert new.args == pytest.approx(2 * np.array(old.args))
            assert new.kwargs["width"] == pytest.approx(2 * old.kwargs["width"])


def test_projected_length_accounts_for_depth_and_ignores_clipped_points():
    camera = Camera()
    camera.prepare(1000, 700)
    forward, right = -camera.view[2, :3], camera.view[0, :3]
    near, far = camera.eye + 2 * forward, camera.eye + 4 * forward
    assert camera.projected_length(near, .1) == pytest.approx(2 * camera.projected_length(far, .1))
    for point in (near, far):
        projected_span = np.linalg.norm(np.array(camera.project(point + .1 * right)) - camera.project(point))
        assert camera.projected_length(point, .1) == pytest.approx(projected_span)
    for depth in (-1, .01, 51):
        assert camera.projected_length(camera.eye + depth * forward, .1) is None
