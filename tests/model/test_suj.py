import numpy as np

from leonardo.model.suj import SUJArmSetupState, SUJJointState
from leonardo.model.transforms import trans_x, trans_y, trans_z


def test_suj_joint_state_defaults_to_locked() -> None:
    state = SUJJointState()
    assert state.brake_locked is True
    assert state.joint_values == ()


def test_suj_transform_composition() -> None:
    setup = SUJArmSetupState(
        T_world_cart=trans_x(1.0),
        T_cart_suj=trans_y(2.0),
        T_suj_active_arm_base=trans_z(3.0),
        brake_locked=True,
    )
    assert setup.brake_locked is True
    assert np.allclose(setup.T_world_arm_base()[:3, 3], np.array([1.0, 2.0, 3.0]))

