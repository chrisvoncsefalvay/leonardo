import math

import numpy as np
import pytest

from leonardo.model.transforms import (
    assert_transform,
    homogeneous,
    inverse,
    rot_x,
    rot_y,
    rot_z,
    trans_x,
)


def test_rotations_are_orthonormal() -> None:
    for rotation in (rot_x(0.2), rot_y(-0.3), rot_z(math.pi / 2)):
        assert np.allclose(rotation.T @ rotation, np.eye(3))
        assert np.isclose(np.linalg.det(rotation), 1.0)


def test_homogeneous_inverse_round_trip() -> None:
    transform = homogeneous(rot_z(0.5), np.array([1.0, 2.0, 3.0]))
    assert np.allclose(transform @ inverse(transform), np.eye(4))


def test_translation_helper() -> None:
    transform = trans_x(0.25)
    assert np.allclose(transform[:3, 3], np.array([0.25, 0.0, 0.0]))


def test_assert_transform_rejects_bad_bottom_row() -> None:
    transform = np.eye(4)
    transform[3, 3] = 2.0
    with pytest.raises(ValueError):
        assert_transform(transform)

