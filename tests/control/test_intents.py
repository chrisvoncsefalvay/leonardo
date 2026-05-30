import pytest

from leonardo.control.intents import ControlIntent, ControlMode, ControlTarget


def test_control_intent_normalises_enums_and_values() -> None:
    intent = ControlIntent(
        source_id="keyboard",
        target="PSM1",
        mode="joint_position",
        frame="psm_base",
        values={"outer_yaw": 0},
    )
    assert intent.target is ControlTarget.PSM1
    assert intent.mode is ControlMode.JOINT_POSITION
    assert intent.values["outer_yaw"] == 0.0


def test_joint_intent_requires_values() -> None:
    with pytest.raises(ValueError):
        ControlIntent(
            source_id="keyboard",
            target="PSM1",
            mode="joint_position",
            frame="psm_base",
            values={},
        )


def test_camera_twist_targets_ecm() -> None:
    with pytest.raises(ValueError):
        ControlIntent(
            source_id="mouse",
            target="PSM1",
            mode="camera_twist",
            frame="camera",
            values={"yaw": 1.0},
        )

