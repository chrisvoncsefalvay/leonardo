import pytest

from leonardo.control.intents import ControlIntent
from leonardo.control.resolver import CommandResolver


def test_resolver_maps_joint_position_to_robot_command() -> None:
    intent = ControlIntent(
        source_id="test",
        target="PSM1",
        mode="joint_position",
        frame="psm_base",
        values={"outer_yaw": 0.1, "insertion": 0.02},
        scale=2.0,
        timestamp_s=12.0,
    )
    command = CommandResolver().resolve(intent)
    assert command is not None
    assert command.joint_names == ("outer_yaw", "insertion")
    assert command.values == (0.2, 0.04)
    assert command.units["outer_yaw"] == "rad"
    assert command.units["insertion"] == "m"


def test_resolver_does_not_fake_unsupported_modes() -> None:
    intent = ControlIntent(
        source_id="test",
        target="PSM1",
        mode="joint_velocity",
        frame="psm_base",
        values={"outer_yaw": 0.1},
    )
    with pytest.raises(NotImplementedError):
        CommandResolver().resolve(intent)


def test_resolver_suppresses_clutched_motion() -> None:
    intent = ControlIntent(
        source_id="test",
        target="PSM1",
        mode="joint_position",
        frame="psm_base",
        values={"outer_yaw": 0.1},
        clutch=True,
    )
    assert CommandResolver().resolve(intent) is None

