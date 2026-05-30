"""Patient-side manipulator kinematic scaffold."""

from __future__ import annotations

from dataclasses import dataclass
from typing import ClassVar

import numpy as np

from leonardo.model.dh import DHParameter
from leonardo.model.transforms import homogeneous, rot_y, rot_z, trans_z

PSM_JOINT_NAMES: tuple[str, ...] = (
    "outer_yaw",
    "outer_pitch",
    "insertion",
    "tool_roll",
    "wrist_pitch",
    "wrist_yaw",
    "jaw",
)


@dataclass(frozen=True)
class PSMJointState:
    """Logical PSM joint vector.

    Rotational joints are radians. Insertion is metres.
    """

    outer_yaw: float
    outer_pitch: float
    insertion: float
    tool_roll: float
    wrist_pitch: float
    wrist_yaw: float
    jaw: float

    names: ClassVar[tuple[str, ...]] = PSM_JOINT_NAMES

    def as_vector(self) -> np.ndarray:
        return np.array(
            [
                self.outer_yaw,
                self.outer_pitch,
                self.insertion,
                self.tool_roll,
                self.wrist_pitch,
                self.wrist_yaw,
                self.jaw,
            ],
            dtype=float,
        )

    @classmethod
    def from_vector(cls, values: np.ndarray | list[float] | tuple[float, ...]) -> PSMJointState:
        values_array = np.asarray(values, dtype=float)
        if values_array.shape != (7,):
            raise ValueError("PSM joint vector must have shape (7,)")
        return cls(*values_array.tolist())


@dataclass(frozen=True)
class PSMKinematicModel:
    """PSM FK scaffold with explicit TODOs for calibrated constants."""

    dh_parameters: tuple[DHParameter, ...] = (
        # TODO(dVRK): Fill calibrated PSM DH constants from dVRK shared PSM kinematic files
        # and cross-check them against the authored Isaac USD articulation.
        DHParameter(a=0.0, alpha=0.0, d=0.0),
        DHParameter(a=0.0, alpha=0.0, d=0.0),
        DHParameter(a=0.0, alpha=0.0, d=0.0, joint_type="prismatic"),
        DHParameter(a=0.0, alpha=0.0, d=0.0),
        DHParameter(a=0.0, alpha=0.0, d=0.0),
        DHParameter(a=0.0, alpha=0.0, d=0.0),
    )

    def fk(self, joint_state: PSMJointState) -> dict[str, np.ndarray]:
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
        frames["tool_roll"] = frames["insertion"] @ homogeneous(
            rot_z(joint_state.tool_roll),
            np.zeros(3),
        )
        frames["wrist_pitch"] = frames["tool_roll"] @ homogeneous(
            rot_y(joint_state.wrist_pitch),
            np.zeros(3),
        )
        frames["wrist_yaw"] = frames["wrist_pitch"] @ homogeneous(
            rot_z(joint_state.wrist_yaw),
            np.zeros(3),
        )
        frames["jaw"] = frames["wrist_yaw"]
        frames["tool_tip"] = frames["wrist_yaw"]
        return frames
