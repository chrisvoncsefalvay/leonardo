"""Transmission helpers."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class LinearTransmission:
    """Linear transmission using a dense matrix."""

    matrix: np.ndarray
    input_names: tuple[str, ...]
    output_names: tuple[str, ...]

    def __post_init__(self) -> None:
        matrix = np.asarray(self.matrix, dtype=float)
        if matrix.shape != (len(self.output_names), len(self.input_names)):
            raise ValueError("matrix shape must match output and input names")
        object.__setattr__(self, "matrix", matrix)

    def forward(self, values: Sequence[float] | np.ndarray) -> np.ndarray:
        values_array = np.asarray(values, dtype=float)
        if values_array.shape != (len(self.input_names),):
            raise ValueError("input vector has the wrong shape")
        return self.matrix @ values_array

    def inverse(self, values: Sequence[float] | np.ndarray) -> np.ndarray:
        values_array = np.asarray(values, dtype=float)
        if values_array.shape != (len(self.output_names),):
            raise ValueError("output vector has the wrong shape")
        return np.linalg.solve(self.matrix, values_array)

