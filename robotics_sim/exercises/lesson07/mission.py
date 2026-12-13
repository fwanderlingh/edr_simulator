"""Lesson 7 mission policy. All low-level components are the saved Student code.

No completed escape policy is distributed. Fill command(), save and use
Lesson 7 > Run the escape-room mission > Reload exercise > Start (120 s).
"""

from .api import MissionCommand
from ._runtime import EscapeController


# Settings are read on construction, including after Reload exercise.
INITIAL_PHASE = "START"
REACH = 0.78             # desired target distance in the manipulator-base frame [m]
WAYPOINTS = ()          # optional navigation poses (x [m], y [m], yaw [rad])
EXIT_WAYPOINTS = ()     # optional exit navigation poses, with the same units
COLLECT_MEDKIT = False  # optional +10-point objective; the main mission is worth 100
MEDKIT_WAYPOINTS = ()   # optional approach poses for the medkit


class StudentEscapeController(EscapeController):
    def command(self, observation):
        """Return MissionCommand; keep state in self.phase or your own attributes.

        observation: time, pose, base_arrived, crate_moved, door_open, outside,
        medkit_collected (optional bonus). REACH accepts target="medkit".
        self.components.base_goal(pose, target_xy, reach) calls your Lesson 6
        choose_base_goal. The runtime executes NAVIGATE through your Lesson 4
        sectors/supervisor and Lesson 3 pose controller; REACH through your
        Lesson 5 arm model/controller and Lesson 6 frame transformations.
        Only the environment can confirm crate_moved, door_open and completion.

        Initialization is supplied, as in the earlier controller exercises:
        self.phase = INITIAL_PHASE, self.index = 0, self.goal = None;
        self.components, self.reach, self.waypoints and self.exit_waypoints
        are already available. Complete this method without writing __init__.
        """
        # TODO: coordinate navigation, positioning, interaction and exit.
        raise NotImplementedError("Mission not implemented: complete StudentEscapeController.command in lesson07/mission.py")
