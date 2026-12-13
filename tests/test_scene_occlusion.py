"""Compare vector visibility with independent rays through visual geometry."""

import numpy as np
from PIL import Image, ImageDraw
import pybullet as bullet
import pytest

from robotics_sim.session import ActivitySession
from robotics_sim.geometry.rotations import matrix_to_quaternion, quaternion_to_matrix
from robotics_sim.sim.camera import Camera
from robotics_sim.sim.scene_renderer import BoxScene


def visual_box_raycast(session, origins, endpoints):
    """Query visual boxes in an isolated client, including noncolliding paint.

    Runtime collision rays deliberately ignore floor markings. Copy their visual
    dimensions and poses to query-only collision boxes so they still participate
    in the independent visibility reference, without changing mission physics.
    Decorative wheels remain excluded from the box occlusion comparison.
    """
    source = session.world.physics.client
    client = bullet.connect(bullet.DIRECT)
    assert client >= 0
    try:
        bodies = {}
        for index in range(bullet.getNumBodies(physicsClientId=source)):
            body = bullet.getBodyUniqueId(index, physicsClientId=source)
            if body in session.robot.wheels:
                continue
            pose = bullet.getBasePositionAndOrientation(body, physicsClientId=source)
            for shape in bullet.getVisualShapeData(body, physicsClientId=source):
                assert shape[1] == -1 and shape[2] == bullet.GEOM_BOX
                collision = bullet.createCollisionShape(bullet.GEOM_BOX,
                    halfExtents=np.asarray(shape[3]) / 2, physicsClientId=client)
                # Preserve double precision at adjoining wall/door surfaces;
                # PyBullet's multiplyTransforms rounds poses to float32.
                rotation = quaternion_to_matrix(pose[1])
                position = np.asarray(pose[0]) + rotation @ shape[5]
                orientation = matrix_to_quaternion(rotation @ quaternion_to_matrix(shape[6]))
                proxy = bullet.createMultiBody(baseMass=0, baseCollisionShapeIndex=collision,
                    basePosition=position, baseOrientation=orientation, physicsClientId=client)
                bodies[proxy] = body
        return [(bodies.get(hit[0], -1), hit[2]) for hit in bullet.rayTestBatch(
            origins, endpoints, physicsClientId=client)]
    finally:
        bullet.disconnect(client)


def visibility_mismatches(session, scene, camera):
    """Rasterize ownership; independent visual-box rays give the visible body."""
    camera.prepare(720, 520)
    owners = Image.new("I", (camera.width, camera.height), 0)
    edges = Image.new("L", owners.size, 0)
    paint, edge = ImageDraw.Draw(owners), ImageDraw.Draw(edges)
    for face in scene.faces(camera):
        if face.key[0] <= 0:
            continue
        points = list(zip(face.coordinates[::2], face.coordinates[1::2]))
        paint.polygon(points, fill=scene.shapes[face.key[0]][0])
        edge.line(points + [points[0]], fill=255, width=5)
    # Exclude polygon edges: Tk/Pillow rounding and ray intersection tolerances
    # differ there. Decorative wheels are excluded from this box comparison.
    pixels = [(x, y) for y in range(7, camera.height, 9)
              for x in range(7, camera.width, 9) if edges.getpixel((x, y)) == 0]
    inv = np.linalg.inv(camera.transform)
    ndc = np.array([(2 * (x + .5) / camera.width - 1,
                     1 - 2 * (y + .5) / camera.height, 1, 1) for x, y in pixels])
    far = ndc @ inv.T
    far = far[:, :3] / far[:, 3, None]
    hits = visual_box_raycast(session, [camera.eye] * len(far), far)
    compared, mismatches = 0, []
    for pixel, (body, _) in zip(pixels, hits):
        visible = owners.getpixel(pixel)
        if visible in session.robot.wheels or body == -1:
            continue
        compared += 1
        if visible != body:
            mismatches.append((pixel, visible, body))
    return compared, mismatches


def test_visibility_reference_includes_noncolliding_exit_markings():
    session = ActivitySession("7")
    try:
        origins, endpoints = [(3.1, 3.95, 1)], [(3.1, 3.95, -.1)]
        before = session.world.raycast(origins, endpoints)
        visible, _ = visual_box_raycast(session, origins, endpoints)[0]
        assert visible in session.world.preview_groups['exit']
        assert not bullet.getCollisionShapeData(visible, -1,
            physicsClientId=session.world.physics.client)
        assert before[0][0] != visible
        assert session.world.raycast(origins, endpoints) == before
    finally:
        session.close()


@pytest.mark.parametrize("yaw,pitch", [
    (0, -30), (45, -55), (90, -35), (135, -65),
    (180, -30), (225, -55), (270, -35), (315, -65),
])
@pytest.mark.parametrize("moving", [False, True], ids=['initial', 'moving'])
def test_escape_room_occlusion_matches_physics_from_all_sides(yaw, pitch, moving):
    session = ActivitySession("7")
    try:
        scene, camera = BoxScene(session.world), Camera()
        for name, value in session.world.preview_camera.items():
            setattr(camera, name, value)
        camera.yaw, camera.pitch = yaw, pitch
        camera.prepare(720, 520)
        scene.faces(camera)
        room_tree = scene._surface_tree
        if moving:
            bullet.resetBasePositionAndOrientation(session.robot.body_id,
                (.60, .80, session.robot.pose().z), bullet.getQuaternionFromEuler((0, 0, .9)),
                physicsClientId=session.world.physics.client)
            session.robot.after_step()
        compared, mismatches = visibility_mismatches(session, scene, camera)
        assert scene._surface_tree is room_tree
        assert compared > 500
        assert not mismatches, f"Wrong occlusion at yaw={yaw}, pitch={pitch}: {mismatches[:8]}"
        # Orbiting reuses the geometry partition rather than rebuilding it.
        tree = scene._surface_tree
        camera.yaw += 3
        camera.prepare(720, 520)
        scene.faces(camera)
        assert scene._surface_tree is tree
    finally:
        session.close()
