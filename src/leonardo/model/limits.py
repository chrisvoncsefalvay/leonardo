"""Joint limit data structures."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True)
class JointLimit:
    """Scalar joint limits with explicit units."""

    lower: float
    upper: float
    unit: str

    def contains(self, value: float) -> bool:
        return self.lower <= value <= self.upper


@dataclass(frozen=True)
class JointLimitSet:
    """Named joint limits."""

    limits: Mapping[str, JointLimit]

    def validate(self, values: Mapping[str, float]) -> list[str]:
        """Return names whose values are outside configured limits."""
        violations: list[str] = []
        for name, value in values.items():
            limit = self.limits.get(name)
            if limit is not None and not limit.contains(value):
                violations.append(name)
        return violations

