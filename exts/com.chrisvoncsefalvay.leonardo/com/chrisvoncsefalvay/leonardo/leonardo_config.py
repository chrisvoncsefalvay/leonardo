"""Small config helpers shared by the LeOnardo Isaac pane and tests."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def yaml_scalar(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)):
        return str(value)
    return json.dumps(str(value))


def update_yaml_scalars(text: str, updates: dict[tuple[str, ...], Any]) -> str:
    """Update known scalar YAML keys while preserving comments and layout."""
    out: list[str] = []
    stack: list[tuple[int, str]] = []
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or stripped.startswith("-"):
            out.append(line)
            continue

        indent = len(line) - len(line.lstrip(" "))
        if ":" not in stripped:
            out.append(line)
            continue
        key, rest = stripped.split(":", 1)
        if not key.replace("_", "").isalnum():
            out.append(line)
            continue
        while stack and indent <= stack[-1][0]:
            stack.pop()
        path = tuple(item[1] for item in stack) + (key,)
        if path in updates:
            out.append(f"{' ' * indent}{key}: {yaml_scalar(updates[path])}")
            continue
        out.append(line)
        if rest.strip() == "":
            stack.append((indent, key))

    ending = "\n" if text.endswith("\n") else ""
    return "\n".join(out) + ending


def save_teleop_config(
    config_path: Path,
    *,
    scene_usd: str | None = None,
    left_port: str,
    right_port: str,
    left_id: str,
    right_id: str,
    connect_calibrate: bool,
    limit_feedback: bool,
    require_preflight: bool,
    every_n_ticks: int,
    max_step_per_update: float,
    servo_torque_limit: float,
    servo_acceleration: float,
    align_on_start: bool,
    align_hold_after_completion: bool,
    align_max_step_per_update: float,
    align_max_delta_per_axis: float,
    align_extreme_margin: float,
    align_max_ticks: int,
    gripper_closed_value: float,
    manual_tool_yaw_deg: float = 0.0,
    manual_base_pitch_deg: float = 0.0,
    manual_y_offset_m: float = 0.0,
    manual_left_tool_yaw_deg: float | None = None,
    manual_left_base_pitch_deg: float | None = None,
    manual_left_y_offset_m: float | None = None,
    manual_right_tool_yaw_deg: float | None = None,
    manual_right_base_pitch_deg: float | None = None,
    manual_right_y_offset_m: float | None = None,
    gripper_open_value: float = 100.0,
    psm_material_mode: str | None = None,
) -> None:
    left_tool_yaw = manual_tool_yaw_deg if manual_left_tool_yaw_deg is None else manual_left_tool_yaw_deg
    left_base_pitch = manual_base_pitch_deg if manual_left_base_pitch_deg is None else manual_left_base_pitch_deg
    left_y_offset = manual_y_offset_m if manual_left_y_offset_m is None else manual_left_y_offset_m
    right_tool_yaw = manual_tool_yaw_deg if manual_right_tool_yaw_deg is None else manual_right_tool_yaw_deg
    right_base_pitch = manual_base_pitch_deg if manual_right_base_pitch_deg is None else manual_right_base_pitch_deg
    right_y_offset = manual_y_offset_m if manual_right_y_offset_m is None else manual_right_y_offset_m
    updates = {
        ("teleoperation", "left_so101", "port"): left_port,
        ("teleoperation", "left_so101", "id"): left_id,
        ("teleoperation", "right_so101", "port"): right_port,
        ("teleoperation", "right_so101", "id"): right_id,
        ("teleoperation", "connect_calibrate"): connect_calibrate,
        ("teleoperation", "limit_feedback", "enabled"): limit_feedback,
        ("teleoperation", "limit_feedback", "require_preflight"): require_preflight,
        ("teleoperation", "limit_feedback", "every_n_ticks"): every_n_ticks,
        ("teleoperation", "limit_feedback", "max_step_per_update"): max_step_per_update,
        ("teleoperation", "manual_control", "tool_yaw_deg"): manual_tool_yaw_deg,
        ("teleoperation", "manual_control", "base_pitch_deg"): manual_base_pitch_deg,
        ("teleoperation", "manual_control", "y_offset_m"): manual_y_offset_m,
        ("teleoperation", "manual_control", "left", "tool_yaw_deg"): left_tool_yaw,
        ("teleoperation", "manual_control", "left", "base_pitch_deg"): left_base_pitch,
        ("teleoperation", "manual_control", "left", "y_offset_m"): left_y_offset,
        ("teleoperation", "manual_control", "right", "tool_yaw_deg"): right_tool_yaw,
        ("teleoperation", "manual_control", "right", "base_pitch_deg"): right_base_pitch,
        ("teleoperation", "manual_control", "right", "y_offset_m"): right_y_offset,
        ("teleoperation", "motion_feedback", "servo_torque_limit"): servo_torque_limit,
        ("teleoperation", "motion_feedback", "servo_acceleration"): servo_acceleration,
        ("teleoperation", "motion_feedback", "align_on_start"): align_on_start,
        ("teleoperation", "motion_feedback", "align_hold_after_completion"): align_hold_after_completion,
        ("teleoperation", "motion_feedback", "align_max_step_per_update"): align_max_step_per_update,
        ("teleoperation", "motion_feedback", "align_max_delta_per_axis"): align_max_delta_per_axis,
        ("teleoperation", "motion_feedback", "align_extreme_margin"): align_extreme_margin,
        ("teleoperation", "motion_feedback", "align_max_ticks"): align_max_ticks,
        ("teleoperation", "gripper", "closed_value"): gripper_closed_value,
        ("teleoperation", "gripper", "open_value"): gripper_open_value,
        ("arms", "left", "gripper_source", "closed_value"): gripper_closed_value,
        ("arms", "left", "gripper_source", "open_value"): gripper_open_value,
        ("arms", "right", "gripper_source", "closed_value"): gripper_closed_value,
        ("arms", "right", "gripper_source", "open_value"): gripper_open_value,
    }
    if scene_usd:
        updates[("scene", "usd")] = scene_usd
    if psm_material_mode:
        updates[("scene", "psm_material_mode")] = psm_material_mode
    text = config_path.read_text(encoding="utf-8")
    config_path.write_text(update_yaml_scalars(text, updates), encoding="utf-8")
