"""UDP external client adapter placeholder."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.control.intents import ControlIntent


@dataclass
class UDPAdapter:
    """Milestone 0 placeholder for UDP clients."""

    source_id: str = "udp"

    def read(self) -> ControlIntent | None:
        return None

