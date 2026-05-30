"""Isaac robot asset builder stubs."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.sim.isaac.articulation import require_isaac


@dataclass(frozen=True)
class IsaacBuildPlan:
    """Description of an Isaac asset build request."""

    robot_name: str
    output_usd_path: str


class IsaacRobotBuilder:
    """Milestone 1 robot builder."""

    def build(self, plan: IsaacBuildPlan) -> None:
        require_isaac()
        raise RuntimeError("Isaac robot building is scheduled for milestone 1")

