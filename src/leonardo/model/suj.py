"""Setup joint model."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from leonardo.model.transforms import assert_transform


@dataclass(frozen=True)
class SUJJointState:
    """Raw SUJ joint state.

    SUJ is setup state, not teleoperation motion.
    """

    joint_values: tuple[float, ...] = field(default_factory=tuple)
    brake_locked: bool = True


@dataclass(frozen=True)
class SUJArmSetupState:
    """Setup transform chain for one active arm."""

    T_world_cart: np.ndarray
    T_cart_suj: np.ndarray
    T_suj_active_arm_base: np.ndarray
    brake_locked: bool = True

    def T_world_arm_base(self) -> np.ndarray:
        """Compose the world-to-active-arm-base transform."""
        return (
            assert_transform(self.T_world_cart)
            @ assert_transform(self.T_cart_suj)
            @ assert_transform(self.T_suj_active_arm_base)
        )

