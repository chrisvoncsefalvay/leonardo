import numpy as np

from leonardo.model.ecm import ECMJointState, ECMKinematicModel


def test_ecm_joint_vector_order() -> None:
    state = ECMJointState(1.0, 2.0, 0.3, 4.0)
    assert state.names == ("outer_yaw", "outer_pitch", "insertion", "roll")
    assert np.allclose(state.as_vector(), np.array([1.0, 2.0, 0.3, 4.0]))


def test_ecm_fk_returns_camera_frame() -> None:
    model = ECMKinematicModel()
    frames = model.fk(ECMJointState(0.0, 0.0, 0.2, 0.0))
    assert set(frames) >= {"base", "insertion", "roll", "camera"}
    assert frames["camera"].shape == (4, 4)
    assert np.allclose(frames["insertion"][:3, 3], np.array([0.0, 0.0, 0.2]))

