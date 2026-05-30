"""SO-101 adapter placeholder.

SO-101 is an adapter, not the canonical robot model.
"""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.control.intents import ControlIntent


@dataclass
class SO101Adapter:
    """Milestone 0 placeholder for SO-101 remapping."""

    source_id: str = "so101"

    def read(self) -> ControlIntent | None:
        return None

