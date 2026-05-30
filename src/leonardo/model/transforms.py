"""Homogeneous transform helpers.

Angles are radians. Distances are metres.
"""

from __future__ import annotations

import math
from typing import Final

import numpy as np

_TOLERANCE: Final[float] = 1e-9


def rot_x(theta: float) -> np.ndarray:
    """Return a 3 by 3 rotation matrix about x."""
    c = math.cos(theta)
    s = math.sin(theta)
    return np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, c, -s],
            [0.0, s, c],
        ],
        dtype=float,
    )


def rot_y(theta: float) -> np.ndarray:
    """Return a 3 by 3 rotation matrix about y."""
    c = math.cos(theta)
    s = math.sin(theta)
    return np.array(
        [
            [c, 0.0, s],
            [0.0, 1.0, 0.0],
            [-s, 0.0, c],
        ],
        dtype=float,
    )


def rot_z(theta: float) -> np.ndarray:
    """Return a 3 by 3 rotation matrix about z."""
    c = math.cos(theta)
    s = math.sin(theta)
    return np.array(
        [
            [c, -s, 0.0],
            [s, c, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def homogeneous(
    rotation: np.ndarray,
    translation: np.ndarray | list[float] | tuple[float, ...],
) -> np.ndarray:
    """Return a 4 by 4 homogeneous transform from rotation and translation."""
    rotation_array = np.asarray(rotation, dtype=float)
    translation_array = np.asarray(translation, dtype=float)
    if rotation_array.shape != (3, 3):
        raise ValueError("rotation must have shape (3, 3)")
    if translation_array.shape != (3,):
        raise ValueError("translation must have shape (3,)")
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rotation_array
    transform[:3, 3] = translation_array
    return assert_transform(transform)


def trans_x(x: float) -> np.ndarray:
    """Return a homogeneous translation along x."""
    return homogeneous(np.eye(3, dtype=float), np.array([x, 0.0, 0.0], dtype=float))


def trans_y(y: float) -> np.ndarray:
    """Return a homogeneous translation along y."""
    return homogeneous(np.eye(3, dtype=float), np.array([0.0, y, 0.0], dtype=float))


def trans_z(z: float) -> np.ndarray:
    """Return a homogeneous translation along z."""
    return homogeneous(np.eye(3, dtype=float), np.array([0.0, 0.0, z], dtype=float))


def inverse(transform: np.ndarray) -> np.ndarray:
    """Return the inverse of a homogeneous transform."""
    transform_array = assert_transform(transform)
    rotation = transform_array[:3, :3]
    translation = transform_array[:3, 3]
    inverse_transform = np.eye(4, dtype=float)
    inverse_transform[:3, :3] = rotation.T
    inverse_transform[:3, 3] = -(rotation.T @ translation)
    return inverse_transform


def assert_transform(transform: np.ndarray) -> np.ndarray:
    """Validate and return a homogeneous transform as a float array."""
    transform_array = np.asarray(transform, dtype=float)
    if transform_array.shape != (4, 4):
        raise ValueError("transform must have shape (4, 4)")
    if not np.all(np.isfinite(transform_array)):
        raise ValueError("transform must contain only finite values")
    if not np.allclose(transform_array[3, :], np.array([0.0, 0.0, 0.0, 1.0]), atol=_TOLERANCE):
        raise ValueError("homogeneous transform bottom row must be [0, 0, 0, 1]")

    rotation = transform_array[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-7):
        raise ValueError("rotation block must be orthonormal")
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-7):
        raise ValueError("rotation block must have determinant 1")
    return transform_array
