"""Denavit-Hartenberg transform helpers."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

import numpy as np

from leonardo.model.transforms import homogeneous, rot_x, rot_z, trans_x, trans_z

JointType = Literal["revolute", "prismatic"]


@dataclass(frozen=True)
class DHParameter:
    """A single standard DH row.

    Standard DH order is:
    RotZ(theta) @ TransZ(d) @ TransX(a) @ RotX(alpha)
    """

    a: float
    alpha: float
    d: float
    theta: float = 0.0
    joint_type: JointType = "revolute"


def standard_dh(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """Return the standard DH transform."""
    return homogeneous(rot_z(theta), np.zeros(3)) @ trans_z(d) @ trans_x(a) @ homogeneous(
        rot_x(alpha),
        np.zeros(3),
    )


def modified_dh(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """Return the modified DH transform.

    Modified DH order used here is:
    RotX(alpha) @ TransX(a) @ RotZ(theta) @ TransZ(d)
    """
    return homogeneous(rot_x(alpha), np.zeros(3)) @ trans_x(a) @ homogeneous(
        rot_z(theta),
        np.zeros(3),
    ) @ trans_z(d)


def chain_standard(parameters: Sequence[DHParameter], joint_values: Sequence[float]) -> np.ndarray:
    """Compose a standard DH chain."""
    if len(parameters) != len(joint_values):
        raise ValueError("parameters and joint_values must have the same length")

    transform = np.eye(4, dtype=float)
    for parameter, value in zip(parameters, joint_values, strict=True):
        if parameter.joint_type == "revolute":
            theta = parameter.theta + value
            d = parameter.d
        elif parameter.joint_type == "prismatic":
            theta = parameter.theta
            d = parameter.d + value
        else:
            raise ValueError(f"unsupported joint type: {parameter.joint_type}")
        transform = transform @ standard_dh(theta=theta, d=d, a=parameter.a, alpha=parameter.alpha)
    return transform

