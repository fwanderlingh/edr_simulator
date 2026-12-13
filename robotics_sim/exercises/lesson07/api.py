"""Supplied command interface; student and private example policies share it."""

from dataclasses import dataclass


@dataclass(frozen=True)
class MissionCommand:
    """NAVIGATE uses goal=(x,y,yaw); REACH target='crate'/'switch'/'medkit'; STOP holds."""
    action: str = "STOP"
    goal: tuple | None = None
    target: str | None = None
