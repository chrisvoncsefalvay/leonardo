"""Robot command contract."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
from types import MappingProxyType

from leonardo.control.intents import ControlMode, ControlTarget


class SafetyStatus(str, Enum):
    """Safety status for a resolved command."""

    OK = "ok"
    BLOCKED = "blocked"
    CLUTCHED = "clutched"


@dataclass(frozen=True)
class RobotCommand:
    """Command resolved for a robot backend."""

    target: ControlTarget
    mode: ControlMode
    joint_names: tuple[str, ...]
    values: tuple[float, ...]
    units: Mapping[str, str]
    frame: str
    source_id: str
    timestamp_s: float
    safety_status: SafetyStatus = SafetyStatus.OK
    notes: tuple[str, ...] = field(default_factory=tuple)

    def __post_init__(self) -> None:
        if len(self.joint_names) != len(self.values):
            raise ValueError("joint_names and values must have the same length")
        if set(self.units) != set(self.joint_names):
            raise ValueError("units must be provided for every joint")
        if any(not math.isfinite(value) for value in self.values):
            raise ValueError("command values must be finite")
        if not math.isfinite(self.timestamp_s):
            raise ValueError("timestamp_s must be finite")
        object.__setattr__(self, "units", MappingProxyType(dict(self.units)))


def infer_joint_unit(joint_name: str) -> str:
    """Infer the expected unit for a logical joint name."""
    if joint_name == "insertion":
        return "m"
    return "rad"

