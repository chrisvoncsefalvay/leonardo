"""Controller adapter protocol."""

from __future__ import annotations

from typing import Protocol

from leonardo.control.intents import ControlIntent


class ControllerAdapter(Protocol):
    """A source adapter that emits canonical control intent."""

    def read(self) -> ControlIntent | None:
        """Read one intent, or return None when there is no input."""

