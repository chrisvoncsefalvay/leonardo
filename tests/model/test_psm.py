import numpy as np

from leonardo.model.psm import PSMJointState, PSMKinematicModel


def test_psm_joint_vector_order() -> None:
    state = PSMJointState(1.0, 2.0, 0.3, 4.0, 5.0, 6.0, 7.0)
    assert state.names == (
        "outer_yaw",
        "outer_pitch",
        "insertion",
        "tool_roll",
        "wrist_pitch",
        "wrist_yaw",
        "jaw",
    )
    assert np.allclose(state.as_vector(), np.array([1.0, 2.0, 0.3, 4.0, 5.0, 6.0, 7.0]))


def test_psm_fk_returns_named_transforms() -> None:
    model = PSMKinematicModel()
    frames = model.fk(PSMJointState(0.0, 0.0, 0.12, 0.0, 0.0, 0.0, 0.0))
    assert set(frames) >= {"base", "insertion", "tool_roll", "wrist_yaw", "tool_tip"}
    assert frames["tool_tip"].shape == (4, 4)
    assert np.allclose(frames["insertion"][:3, 3], np.array([0.0, 0.0, 0.12]))

