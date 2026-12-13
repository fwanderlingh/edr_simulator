"""Cached BSP ordering for opaque primitive scenes with long intersecting faces.

Split fixed polygons in world space once, then insert moving surfaces through
the cached planes. An average depth cannot order a long wall against a prop.
This keeps the retained vector viewport instead of adding a raster backend.
"""

from dataclasses import dataclass, replace

import numpy as np


EPSILON = 1e-8


@dataclass
class Surface:
    key: tuple
    vertices: np.ndarray
    normal: np.ndarray
    color: str


def split_surface(surface, origin, normal):
    """Return back/front fragments, preserving winding and stable fragment keys."""
    distances = (surface.vertices - origin) @ normal
    back, front = [], []
    previous, previous_distance = surface.vertices[-1], distances[-1]
    for current, distance in zip(surface.vertices, distances):
        if (previous_distance < -EPSILON and distance > EPSILON
                or previous_distance > EPSILON and distance < -EPSILON):
            point = previous + (current - previous) * previous_distance / (previous_distance - distance)
            back.append(point)
            front.append(point)
        if distance <= EPSILON:
            back.append(current)
        if distance >= -EPSILON:
            front.append(current)
        previous, previous_distance = current, distance
    return (replace(surface, key=surface.key + (0,), vertices=np.asarray(back)),
            replace(surface, key=surface.key + (1,), vertices=np.asarray(front)))


def partition_surfaces(surfaces, origin, normal):
    coplanar, back, front = [], [], []
    for surface in surfaces:
        distances = (surface.vertices - origin) @ normal
        behind, ahead = distances.min() < -EPSILON, distances.max() > EPSILON
        if behind and ahead:
            b, f = split_surface(surface, origin, normal)
            back.append(b)
            front.append(f)
        elif behind:
            back.append(surface)
        elif ahead:
            front.append(surface)
        else:
            coplanar.append(surface)
    return coplanar, back, front


class SurfaceTree:
    def __init__(self, surfaces):
        # Static scene construction already puts the enclosing wall planes first.
        splitter = surfaces[0]
        self.origin, self.normal = splitter.vertices[0], splitter.normal
        self.coplanar, back, front = partition_surfaces(surfaces, self.origin, self.normal)
        self.back = SurfaceTree(back) if back else None
        self.front = SurfaceTree(front) if front else None
        self._ordered_eye = None
        self._ordered_static = ()

    def ordered(self, eye, extra_surfaces=()):
        """Insert moving polygons through cached planes without rebuilding them."""
        if extra_surfaces:
            return self._ordered(eye, extra_surfaces)
        key = tuple(eye)
        if key != self._ordered_eye:
            self._ordered_static = tuple(self._ordered(eye))
            self._ordered_eye = key
        return iter(self._ordered_static)

    def _ordered(self, eye, extra_surfaces=()):
        coplanar, back, front = (partition_surfaces(extra_surfaces, self.origin, self.normal)
                                 if extra_surfaces else ((), (), ()))
        if np.dot(eye - self.origin, self.normal) >= 0:
            near, far, near_extra, far_extra = self.front, self.back, front, back
        else:
            near, far, near_extra, far_extra = self.back, self.front, back, front
        if far is not None:
            yield from far.ordered(eye, far_extra)
        elif far_extra:
            yield from SurfaceTree(far_extra).ordered(eye)
        yield from self.coplanar
        yield from coplanar
        if near is not None:
            yield from near.ordered(eye, near_extra)
        elif near_extra:
            yield from SurfaceTree(near_extra).ordered(eye)
