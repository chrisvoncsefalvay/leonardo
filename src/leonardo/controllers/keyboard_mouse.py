"""Deterministic keyboard/mouse adapter with no GUI dependency."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

from leonardo.control.intents import ControlIntent, ControlMode, ControlTarget


@dataclass(frozen=True)
class KeyBinding:
    """Mapping from an abstract key name to one joint delta."""

    key: str
    joint: str
    delta: float


DEFAULT_KEY_BINDINGS: tuple[KeyBinding, ...] = (
    KeyBinding("left", "outer_yaw", -1.0),
    KeyBinding("right", "outer_yaw", 1.0),
    KeyBinding("up", "outer_pitch", 1.0),
    KeyBinding("down", "outer_pitch", -1.0),
    KeyBinding("page_up", "insertion", 1.0),
    KeyBinding("page_down", "insertion", -1.0),
    KeyBinding("q", "tool_roll", -1.0),
    KeyBinding("e", "tool_roll", 1.0),
    KeyBinding("w", "wrist_pitch", 1.0),
    KeyBinding("s", "wrist_pitch", -1.0),
    KeyBinding("a", "wrist_yaw", -1.0),
    KeyBinding("d", "wrist_yaw", 1.0),
    KeyBinding("z", "jaw", -1.0),
    KeyBinding("x", "jaw", 1.0),
)


@dataclass
class KeyboardMouseAdapter:
    """Map abstract key state into a joint-position intent.

    This adapter intentionally accepts key names as data, not GUI events.
    """

    source_id: str = "keyboard_mouse"
    target: ControlTarget = ControlTarget.PSM1
    frame: str = "psm_base"
    step: float = 0.01
    timestamp_s: float = 0.0
    key_bindings: tuple[KeyBinding, ...] = DEFAULT_KEY_BINDINGS
    key_state: dict[str, bool] = field(default_factory=dict)

    def update(self, key_state: Mapping[str, bool], timestamp_s: float | None = None) -> None:
        self.key_state = {str(key): bool(value) for key, value in key_state.items()}
        if timestamp_s is not None:
            self.timestamp_s = float(timestamp_s)

    def read(self) -> ControlIntent | None:
        values: dict[str, float] = {}
        for binding in self.key_bindings:
            if self.key_state.get(binding.key, False):
                values[binding.joint] = values.get(binding.joint, 0.0) + binding.delta * self.step

        if not values:
            return None

        return ControlIntent(
            source_id=self.source_id,
            target=self.target,
            mode=ControlMode.JOINT_POSITION,
            frame=self.frame,
            values=values,
            buttons=frozenset(key for key, pressed in self.key_state.items() if pressed),
            timestamp_s=self.timestamp_s,
        )

