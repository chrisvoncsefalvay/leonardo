"""Rate-limit helpers."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True)
class RateLimit:
    """Maximum absolute delta per update for one scalar."""

    max_delta: float

    def clamp_delta(self, previous: float, desired: float) -> float:
        delta = desired - previous
        if delta > self.max_delta:
            return previous + self.max_delta
        if delta < -self.max_delta:
            return previous - self.max_delta
        return desired


def clamp_values(
    previous: Mapping[str, float],
    desired: Mapping[str, float],
    limits: Mapping[str, RateLimit],
) -> dict[str, float]:
    """Clamp desired values by configured per-joint rate limits."""
    output: dict[str, float] = {}
    for name, value in desired.items():
        limit = limits.get(name)
        output[name] = (
            value
            if limit is None
            else limit.clamp_delta(previous.get(name, value), value)
        )
    return output
