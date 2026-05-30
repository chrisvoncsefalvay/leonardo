"""Typed Isaac articulation bridge stub."""

from __future__ import annotations

import importlib.util
from dataclasses import dataclass

from leonardo.control.commands import RobotCommand


def require_isaac() -> None:
    """Raise if Isaac Sim modules are unavailable."""
    if importlib.util.find_spec("omni") is None:
        raise RuntimeError("Isaac Sim modules are not available in this Python environment")


@dataclass
class IsaacArticulationBridge:
    """Milestone 1 bridge from RobotCommand to Isaac articulation actions."""

    articulation_path: str

    def apply_command(self, command: RobotCommand) -> None:
        require_isaac()
        raise RuntimeError("Isaac articulation command application is scheduled for milestone 1")

