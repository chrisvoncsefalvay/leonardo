"""Endoscopic camera manipulator kinematic scaffold."""

from __future__ import annotations

from dataclasses import dataclass
from typing import ClassVar

import numpy as np

from leonardo.model.dh import DHParameter
from leonardo.model.transforms import homogeneous, rot_y, rot_z, trans_z

ECM_JOINT_NAMES: tuple[str, ...] = (
    "outer_yaw",
    "outer_pitch",
    "insertion",
    "roll",
)


@dataclass(frozen=True)
class ECMJointState:
    """Logical ECM joint vector.

    Rotational joints are radians. Insertion is metres.
    """

    outer_yaw: float
    outer_pitch: float
    insertion: float
    roll: float

    names: ClassVar[tuple[str, ...]] = ECM_JOINT_NAMES

    def as_vector(self) -> np.ndarray:
        return np.array(
            [self.outer_yaw, self.outer_pitch, self.insertion, self.roll],
            dtype=float,
        )

    @classmethod
    def from_vector(cls, values: np.ndarray | list[float] | tuple[float, ...]) -> ECMJointState:
        values_array = np.asarray(values, dtype=float)
        if values_array.shape != (4,):
            raise ValueError("ECM joint vector must have shape (4,)")
        return cls(*values_array.tolist())


@dataclass(frozen=True)
class ECMKinematicModel:
    """ECM FK scaffold with explicit TODOs for calibrated constants."""

    dh_parameters: tuple[DHParameter, ...] = (
        # TODO(dVRK): Fill calibrated ECM DH constants from dVRK shared ECM kinematic files
        # and cross-check them against the authored Isaac USD articulation.
        DHParameter(a=0.0, alpha=0.0, d=0.0),
        DHParameter(a=0.0, alpha=0.0, d=0.0),
        DHParameter(a=0.0, alpha=0.0, d=0.0, joint_type="prismatic"),
        DHParameter(a=0.0, alpha=0.0, d=0.0),
    )

    def fk(self, joint_state: ECMJointState) -> dict[str, np.ndarray]:
        """Return named scaffold frame transforms."""
        frames: dict[str, np.ndarray] = {"base": np.eye(4, dtype=float)}
        frames["outer_yaw"] = frames["base"] @ homogeneous(
            rot_z(joint_state.outer_yaw),
            np.zeros(3),
        )
        frames["outer_pitch"] = frames["outer_yaw"] @ homogeneous(
            rot_y(joint_state.outer_pitch),
            np.zeros(3),
        )
        frames["insertion"] = frames["outer_pitch"] @ trans_z(joint_state.insertion)
        frames["roll"] = frames["insertion"] @ homogeneous(rot_z(joint_state.roll), np.zeros(3))
        frames["camera"] = frames["roll"]
        return frames
