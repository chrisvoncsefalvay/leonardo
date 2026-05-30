"""Scaling helpers for controller values."""

from __future__ import annotations

from collections.abc import Mapping


def apply_scale(values: Mapping[str, float], scale: float) -> dict[str, float]:
    """Return values multiplied by an explicit scale."""
    return {name: value * scale for name, value in values.items()}

