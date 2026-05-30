"""Canonical controller intent contract."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
from types import MappingProxyType


class ControlTarget(str, Enum):
    """Robot target for a control intent."""

    PSM1 = "PSM1"
    PSM2 = "PSM2"
    ECM = "ECM"
    SUJ = "SUJ"


class ControlMode(str, Enum):
    """Canonical control modes."""

    JOINT_POSITION = "joint_position"
    JOINT_VELOCITY = "joint_velocity"
    CARTESIAN_TWIST = "cartesian_twist"
    POSE_DELTA = "pose_delta"
    CAMERA_TWIST = "camera_twist"
    SETUP_POSE = "setup_pose"


@dataclass(frozen=True)
class ControlIntent:
    """Canonical input intent emitted by controller adapters."""

    source_id: str
    target: ControlTarget | str
    mode: ControlMode | str
    frame: str
    values: Mapping[str, float]
    buttons: frozenset[str] = field(default_factory=frozenset)
    clutch: bool = False
    scale: float = 1.0
    timestamp_s: float = 0.0

    def __post_init__(self) -> None:
        target = (
            self.target
            if isinstance(self.target, ControlTarget)
            else ControlTarget(self.target)
        )
        mode = self.mode if isinstance(self.mode, ControlMode) else ControlMode(self.mode)
        values = {str(key): float(value) for key, value in self.values.items()}
        buttons = frozenset(str(button) for button in self.buttons)

        if not self.source_id:
            raise ValueError("source_id must be non-empty")
        if not self.frame:
            raise ValueError("frame must be non-empty")
        if not math.isfinite(self.scale) or self.scale <= 0.0:
            raise ValueError("scale must be a finite positive value")
        if not math.isfinite(self.timestamp_s):
            raise ValueError("timestamp_s must be finite")
        if any(not math.isfinite(value) for value in values.values()):
            raise ValueError("values must be finite")
        if mode in {ControlMode.JOINT_POSITION, ControlMode.JOINT_VELOCITY} and not values:
            raise ValueError("joint intents must include at least one value")
        if mode is ControlMode.CAMERA_TWIST and target is not ControlTarget.ECM:
            raise ValueError("camera_twist intents must target ECM")
        if mode is ControlMode.SETUP_POSE and target is not ControlTarget.SUJ:
            raise ValueError("setup_pose intents must target SUJ")

        object.__setattr__(self, "target", target)
        object.__setattr__(self, "mode", mode)
        object.__setattr__(self, "values", MappingProxyType(values))
        object.__setattr__(self, "buttons", buttons)
