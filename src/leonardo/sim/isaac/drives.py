"""Isaac drive configuration stubs."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.sim.isaac.articulation import require_isaac


@dataclass(frozen=True)
class DriveSettings:
    """Typed drive settings for later Isaac authoring."""

    stiffness: float
    damping: float
    max_force: float


class IsaacDriveConfigurator:
    """Milestone 1 drive configurator."""

    def configure(self, prim_path: str, settings: DriveSettings) -> None:
        require_isaac()
        raise RuntimeError("Isaac drive configuration is scheduled for milestone 1")

