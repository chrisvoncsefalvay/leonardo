"""Learned policy adapter placeholder."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.control.intents import ControlIntent


@dataclass
class PolicyAdapter:
    """Milestone 0 placeholder for policy-generated intents."""

    source_id: str = "policy"

    def read(self) -> ControlIntent | None:
        return None

