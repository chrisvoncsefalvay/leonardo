"""8 mm Large Needle Driver transmission model."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from leonardo.model.transmissions import LinearTransmission

DISK_NAMES: tuple[str, ...] = ("disk_1", "disk_2", "disk_3", "disk_4")
TOOL_SIGNAL_NAMES: tuple[str, ...] = ("roll", "pitch", "yaw", "grip")

# Source: da Vinci Research Kit User Guide, January 2019, Appendix C,
# "8mm Large Needle Driver (Part number: 400006)", coupling matrix.
# Assumption in this model: disk and tool signal coordinates are radians;
# the matrix coefficients are dimensionless transmission ratios.
LND_8MM_COUPLING_MATRIX: np.ndarray = np.array(
    [
        [-1.56323325, 0.0, 0.0, 0.0],
        [0.0, 1.01857984, 0.0, 0.0],
        [0.0, -0.830634273, 0.608862987, 0.608862987],
        [0.0, 0.0, -1.21772597, 1.21772597],
    ],
    dtype=float,
)


@dataclass(frozen=True)
class LargeNeedleDriver8mm:
    """Transmission model for the 8 mm Large Needle Driver, part number 400006."""

    transmission: LinearTransmission = LinearTransmission(
        matrix=LND_8MM_COUPLING_MATRIX,
        input_names=DISK_NAMES,
        output_names=TOOL_SIGNAL_NAMES,
    )

    def disk_to_tool(self, disk_state: Sequence[float] | np.ndarray) -> np.ndarray:
        """Map disk coordinates to tool signal coordinates."""
        return self.transmission.forward(disk_state)

    def tool_to_disk(self, tool_state: Sequence[float] | np.ndarray) -> np.ndarray:
        """Map tool signal coordinates to disk coordinates."""
        return self.transmission.inverse(tool_state)

