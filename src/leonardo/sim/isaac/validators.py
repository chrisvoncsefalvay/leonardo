"""Isaac asset validation stubs."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.sim.isaac.articulation import require_isaac


@dataclass(frozen=True)
class ValidationIssue:
    """One Isaac asset validation issue."""

    path: str
    message: str


class IsaacAssetValidator:
    """Milestone 1 asset validator."""

    def validate(self, root_prim_path: str) -> tuple[ValidationIssue, ...]:
        require_isaac()
        raise RuntimeError("Isaac asset validation is scheduled for milestone 1")

