"""Safety hook scaffolding."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from leonardo.control.commands import RobotCommand


@dataclass(frozen=True)
class SafetyResult:
    """Result of a safety check."""

    allowed: bool
    reason: str = ""


class SafetyHook(Protocol):
    """Protocol for command safety checks."""

    def check(self, command: RobotCommand) -> SafetyResult:
        """Return whether a command is allowed."""


class AllowAllSafetyHook:
    """Milestone 0 placeholder safety hook."""

    def check(self, command: RobotCommand) -> SafetyResult:
        return SafetyResult(allowed=True)

