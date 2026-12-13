"""Supplied mission state and settings; the student implements only command()."""

import math
import sys


class EscapeController:
    """Initialize each policy from the constants in its own exercise module.

    This also supports copying the private solved exercise over mission.py:
    its module-level settings are read exactly like the student's settings.
    Keyword overrides are reserved for explicit programmatic comparisons.
    """

    def __init__(self, components, *, reach=None, waypoints=None, exit_waypoints=None,
                 initial_phase=None, collect_medkit=None):
        settings = sys.modules[type(self).__module__]
        reach = getattr(settings, 'REACH', .78) if reach is None else reach
        initial_phase = getattr(settings, 'INITIAL_PHASE', 'START') if initial_phase is None else initial_phase
        waypoints = getattr(settings, 'WAYPOINTS', ()) if waypoints is None else waypoints
        exit_waypoints = getattr(settings, 'EXIT_WAYPOINTS', ()) if exit_waypoints is None else exit_waypoints
        if not math.isfinite(reach) or reach <= 0:
            raise ValueError('Desired arm reach must be positive and finite.')
        if not isinstance(initial_phase, str) or not initial_phase:
            raise ValueError('Initial mission phase must be a nonempty string.')
        self.components = components
        self.reach = reach
        self.waypoints = self._poses(waypoints)
        self.exit_waypoints = self._poses(exit_waypoints)
        self.medkit_waypoints = self._poses(getattr(settings, 'MEDKIT_WAYPOINTS', ()))
        self.collect_medkit = (getattr(settings, 'COLLECT_MEDKIT', False)
                               if collect_medkit is None else collect_medkit)
        self.phase = initial_phase
        self.index = 0
        self.goal = None

    @staticmethod
    def _poses(values):
        result = tuple(tuple(pose) for pose in values)
        if any(len(pose) != 3 or not all(math.isfinite(v) for v in pose) for pose in result):
            raise ValueError('Waypoints must be finite (x, y, yaw) poses.')
        return result
