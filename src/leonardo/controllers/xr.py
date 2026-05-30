"""XR controller adapter placeholder."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.control.intents import ControlIntent


@dataclass
class XRControllerAdapter:
    """Milestone 0 placeholder for VR/XR controllers."""

    source_id: str = "xr"

    def read(self) -> ControlIntent | None:
        return None

