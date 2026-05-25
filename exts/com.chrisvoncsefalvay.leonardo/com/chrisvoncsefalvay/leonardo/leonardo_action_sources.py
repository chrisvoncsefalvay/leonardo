"""Helpers for choosing live SO-101 action sources in the LeOnardo pane."""

from __future__ import annotations

from typing import Any


def actions_for_preview(status: dict[str, Any]) -> tuple[str, dict[str, dict[str, float]]]:
    """Return the best available SO-101 action source for non-driving previews.

    Bridge actions are preferred because they are the actions actively driving
    the PSMs. When the bridge is idle, the no-drive leader monitor provides a
    safe live source for previewing the mapping before any PSM motion starts.
    """
    bridge_actions = status.get("last_actions", {}) if status.get("running") else {}
    normalized = _normalize_side_actions(bridge_actions)
    if normalized:
        return "bridge", normalized

    monitor = status.get("leader_monitor", {})
    if isinstance(monitor, dict) and monitor.get("running"):
        normalized = _normalize_side_actions(monitor.get("last_actions", {}))
        if normalized:
            return "monitor", normalized
    return "default", {}


def gripper_value_from_status(status: dict[str, Any], sides: tuple[str, ...]) -> float | None:
    """Average the selected live gripper values from bridge or monitor actions."""
    _source, actions = actions_for_preview(status)
    values = []
    for side in sides:
        candidate = actions.get(side)
        if isinstance(candidate, dict) and "gripper" in candidate:
            values.append(float(candidate["gripper"]))
    if not values:
        return None
    return sum(values) / len(values)


def _normalize_side_actions(actions: Any) -> dict[str, dict[str, float]]:
    if not isinstance(actions, dict):
        return {}
    normalized: dict[str, dict[str, float]] = {}
    for side, action in actions.items():
        if side not in {"left", "right"} or not isinstance(action, dict) or not action:
            continue
        side_action: dict[str, float] = {}
        for key, value in action.items():
            try:
                side_action[str(key)] = float(value)
            except (TypeError, ValueError):
                continue
        if side_action:
            normalized[str(side)] = side_action
    return normalized
