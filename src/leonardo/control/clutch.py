"""Clutch helpers."""

from __future__ import annotations

from leonardo.control.intents import ControlIntent


def motion_enabled(intent: ControlIntent) -> bool:
    """Return whether an intent should produce robot motion."""
    return not intent.clutch

