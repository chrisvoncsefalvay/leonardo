from leonardo.control.intents import ControlMode, ControlTarget
from leonardo.controllers.keyboard_mouse import KeyboardMouseAdapter


def test_keyboard_mouse_returns_none_without_input() -> None:
    adapter = KeyboardMouseAdapter()
    assert adapter.read() is None


def test_keyboard_mouse_maps_key_state_to_intent() -> None:
    adapter = KeyboardMouseAdapter(step=0.05)
    adapter.update({"right": True, "left": False, "page_up": True}, timestamp_s=1.25)
    intent = adapter.read()
    assert intent is not None
    assert intent.target is ControlTarget.PSM1
    assert intent.mode is ControlMode.JOINT_POSITION
    assert intent.values["outer_yaw"] == 0.05
    assert intent.values["insertion"] == 0.05
    assert intent.timestamp_s == 1.25
    assert intent.buttons == frozenset({"right", "page_up"})

