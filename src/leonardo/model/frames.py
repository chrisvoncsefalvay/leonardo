"""Frame naming helpers for the patient-side model."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class FrameName:
    """A named frame with optional parent metadata."""

    name: str
    parent: str | None = None


WORLD = FrameName("world")
CART = FrameName("cart", parent=WORLD.name)
PSM_BASE = FrameName("psm_base", parent=CART.name)
ECM_BASE = FrameName("ecm_base", parent=CART.name)
TOOL_TIP = FrameName("tool_tip")

