"""SpaceMouse adapter placeholder."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.control.intents import ControlIntent


@dataclass
class SpaceMouseAdapter:
    """Milestone 0 placeholder for SpaceMouse support."""

    source_id: str = "spacemouse"

    def read(self) -> ControlIntent | None:
        return None

