"""Isaac asset loading stubs."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.sim.isaac.articulation import require_isaac


@dataclass(frozen=True)
class IsaacAssetReference:
    """Reference to an Isaac USD asset."""

    usd_path: str
    prim_path: str


class IsaacAssetLoader:
    """Milestone 1 asset loader."""

    def load(self, reference: IsaacAssetReference) -> None:
        require_isaac()
        raise RuntimeError("Isaac asset loading is scheduled for milestone 1")

