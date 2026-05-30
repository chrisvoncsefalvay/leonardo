import math

import numpy as np

from leonardo.model.dh import DHParameter, chain_standard, standard_dh


def test_standard_dh_pure_x_translation() -> None:
    transform = standard_dh(theta=0.0, d=0.0, a=0.25, alpha=0.0)
    assert np.allclose(transform[:3, 3], np.array([0.25, 0.0, 0.0]))


def test_standard_dh_rotation_then_translation() -> None:
    transform = standard_dh(theta=math.pi / 2, d=0.0, a=1.0, alpha=0.0)
    assert np.allclose(transform[:3, 3], np.array([0.0, 1.0, 0.0]))


def test_chain_standard_prismatic_joint() -> None:
    parameters = [DHParameter(a=0.0, alpha=0.0, d=0.1, joint_type="prismatic")]
    transform = chain_standard(parameters, [0.2])
    assert np.allclose(transform[:3, 3], np.array([0.0, 0.0, 0.3]))

