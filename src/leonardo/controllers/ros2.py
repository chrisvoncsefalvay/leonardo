"""ROS2 external client adapter placeholder."""

from __future__ import annotations

from dataclasses import dataclass

from leonardo.control.intents import ControlIntent


@dataclass
class ROS2Adapter:
    """Milestone 0 placeholder for ROS2 clients."""

    source_id: str = "ros2"

    def read(self) -> ControlIntent | None:
        return None

