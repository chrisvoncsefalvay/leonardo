"""Bidirectional SO-101 leader to dVRK PSM mapping helpers."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any


SO101_ACTION_KEYS = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"}
SO101_SOURCE_RANGES = {
    "shoulder_pan": (-100.0, 100.0),
    "shoulder_lift": (-100.0, 100.0),
    "elbow_flex": (-100.0, 100.0),
    "wrist_flex": (-100.0, 100.0),
    "wrist_roll": (-100.0, 100.0),
    "gripper": (0.0, 100.0),
}
DEFAULT_GRIPPER_SOURCE_RANGE = (0.0, 100.0)
DVRK_JAW_TARGET_RANGE_DEG = (0.0, 42.0)
ALIGNMENT_GUARD_KEYS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


@dataclass
class BidirectionalTargets:
    targets: dict[str, float]
    feedback: dict[str, float] = field(default_factory=dict)
    limited: bool = False
    limit_reasons: dict[str, str] = field(default_factory=dict)


def clamp(v: float, lo: float, hi: float) -> float:
    if hi < lo:
        lo, hi = hi, lo
    return max(lo, min(hi, v))


def linear(v: float, src: tuple[float, float], dst: tuple[float, float]) -> float:
    v = clamp(v, src[0], src[1])
    alpha = (v - src[0]) / (src[1] - src[0])
    return dst[0] + alpha * (dst[1] - dst[0])


def inverse_linear(v: float, src: tuple[float, float], dst: tuple[float, float]) -> float:
    return linear(v, dst, src)


def normalize_action(raw: dict[str, Any]) -> dict[str, float]:
    action: dict[str, float] = {}
    for key, value in raw.items():
        normalized = key.replace("/", ".").removesuffix(".pos")
        if normalized in SO101_ACTION_KEYS:
            action[normalized] = float(value)
    return action


def split_raw_action(raw_action: dict[str, Any]) -> dict[str, dict[str, float]]:
    split = {"left": {}, "right": {}}
    for key, value in raw_action.items():
        if key in split and isinstance(value, dict):
            split[key].update(value)
            continue
        normalized = key.replace("/", ".")
        if normalized.startswith(("left.", "left_")):
            split["left"][normalized.replace("left.", "").replace("left_", "", 1)] = float(value)
        elif normalized.startswith(("right.", "right_")):
            split["right"][normalized.replace("right.", "").replace("right_", "", 1)] = float(value)
        else:
            split["left"][normalized] = float(value)
    return {side: normalize_action(action) for side, action in split.items()}


def psm_targets_from_so101(action: dict[str, float], arm_cfg: dict[str, Any]) -> dict[str, float]:
    return bidirectional_targets_from_so101(action, arm_cfg).targets


def so101_action_from_psm_drive_targets(stage: Any, arm_cfg: dict[str, Any]) -> dict[str, float]:
    """Invert the authored PSM drive targets into a best-effort SO-101 pose.

    This is used only for gentle leader alignment. The dVRK tool yaw is coupled
    to SO-101 wrist flex in the forward map, so the inverse map treats
    tool_pitch as the primary wrist-flex source and only falls back to tool_yaw
    when tool_pitch has no readable drive target.
    """
    jp = arm_cfg["joint_paths"]
    targets = {
        name: joint_drive_target(stage, joint_path)
        for name, joint_path in jp.items()
    }
    action: dict[str, float] = {}
    _maybe_set_inverse(action, "shoulder_pan", targets.get("base_yaw"), (-100.0, 100.0), (-45.0, 45.0))
    _maybe_set_inverse(action, "shoulder_lift", targets.get("pitch"), (-100.0, 100.0), (-35.0, 35.0))
    _maybe_set_inverse(action, "elbow_flex", targets.get("insertion"), (-100.0, 100.0), (0.20, 0.0))
    _maybe_set_inverse(action, "wrist_flex", targets.get("tool_pitch"), (-100.0, 100.0), (-55.0, 55.0))
    _maybe_set_inverse(action, "wrist_roll", targets.get("tool_roll"), (-100.0, 100.0), (-170.0, 170.0))

    if "wrist_flex" not in action and arm_cfg.get("tool_yaw_coupling"):
        coupling = arm_cfg["tool_yaw_coupling"]
        source_range = _range_from_config(coupling.get("source_range"), (-100.0, 100.0))
        target_range = _range_from_config(coupling.get("target_range_deg"), (-35.0, 35.0))
        _maybe_set_inverse(action, "wrist_flex", targets.get("tool_yaw"), source_range, target_range)

    gripper_range = gripper_source_range(arm_cfg)
    jaw_target = targets.get("jaw_left")
    if jaw_target is None and targets.get("jaw_right") is not None:
        jaw_target = -float(targets["jaw_right"])
    _maybe_set_inverse(action, "gripper", jaw_target, gripper_range, DVRK_JAW_TARGET_RANGE_DEG)
    return action


def joint_drive_target(stage: Any, joint_path: str) -> float | None:
    prim = stage.GetPrimAtPath(joint_path) if stage is not None else None
    if not prim:
        return None
    attr_names = ["drive:angular:physics:targetPosition", "drive:linear:physics:targetPosition"]
    get_type_name = getattr(prim, "GetTypeName", None)
    if get_type_name is not None and get_type_name() == "PhysicsPrismaticJoint":
        attr_names.reverse()
    for attr_name in attr_names:
        attr = prim.GetAttribute(attr_name)
        if not attr:
            continue
        value = attr.Get()
        if value is not None and math.isfinite(float(value)):
            return float(value)
    return None


def feedback_from_so101_action(action: dict[str, float]) -> dict[str, float]:
    return {f"{key}.pos": float(value) for key, value in action.items() if key in SO101_ACTION_KEYS}


def alignment_guard_reasons(
    current_actions: dict[str, dict[str, float]],
    target_actions: dict[str, dict[str, float]],
    *,
    max_delta: float | None,
    block_extreme_targets: bool,
    extreme_margin: float,
) -> dict[str, list[str]]:
    """Return physical-alignment refusal reasons by side.

    Leader alignment writes SO-101 servo goals. Rate limiting makes motion slow,
    but it does not make a bad target safe. This guard refuses targets that are
    far from the current hand pose or sit near a calibrated source limit.
    """
    reasons: dict[str, list[str]] = {}
    max_delta = None if max_delta is None or max_delta <= 0 else float(max_delta)
    extreme_margin = max(0.0, float(extreme_margin))
    for side, targets in target_actions.items():
        current = current_actions.get(side, {})
        side_reasons: list[str] = []
        for key in ALIGNMENT_GUARD_KEYS:
            if key not in targets:
                continue
            target = float(targets[key])
            source_range = SO101_SOURCE_RANGES.get(key)
            if block_extreme_targets and source_range and extreme_margin > 0:
                lo, hi = source_range
                current_value = current.get(key)
                already_near_target = (
                    current_value is not None
                    and max_delta is not None
                    and abs(float(current_value) - target) <= max_delta
                )
                if not already_near_target and (target <= lo + extreme_margin or target >= hi - extreme_margin):
                    side_reasons.append(f"{key} target {target:.2f} is near source limit [{lo:.0f}, {hi:.0f}]")
            if max_delta is None or key not in current:
                continue
            delta = target - float(current[key])
            if abs(delta) > max_delta:
                side_reasons.append(f"{key} delta {delta:.2f} exceeds max {max_delta:.2f}")
        if side_reasons:
            reasons[side] = side_reasons
    return reasons


def gripper_source_range(arm_cfg: dict[str, Any]) -> tuple[float, float]:
    cfg = arm_cfg.get("gripper_source", {})
    closed = float(cfg.get("closed_value", DEFAULT_GRIPPER_SOURCE_RANGE[0]))
    open_ = float(cfg.get("open_value", DEFAULT_GRIPPER_SOURCE_RANGE[1]))
    closed = clamp(closed, 0.0, 99.0)
    open_ = clamp(open_, closed + 1.0, 100.0)
    return closed, open_


def _maybe_set_inverse(
    action: dict[str, float],
    source_axis: str,
    target_value: float | None,
    source_range: tuple[float, float],
    target_range: tuple[float, float],
) -> None:
    if target_value is None:
        return
    source_value = inverse_linear(float(target_value), source_range, target_range)
    lo, hi = SO101_SOURCE_RANGES[source_axis]
    action[source_axis] = clamp(source_value, lo, hi)


def bidirectional_targets_from_so101(
    action: dict[str, float],
    arm_cfg: dict[str, Any],
    stage: Any | None = None,
    feedback_tolerance: float = 1e-4,
) -> BidirectionalTargets:
    jp = arm_cfg["joint_paths"]
    result = BidirectionalTargets(targets={})
    axis_specs = (
        ("shoulder_pan", jp["base_yaw"], (-100.0, 100.0), (-45.0, 45.0)),
        ("shoulder_lift", jp["pitch"], (-100.0, 100.0), (-35.0, 35.0)),
        # In these challenge PSM USDs, 0.0 is the authored working extension
        # near the phantom; larger prismatic values retract the tool chain.
        ("elbow_flex", jp["insertion"], (-100.0, 100.0), (0.20, 0.0)),
        ("wrist_flex", jp["tool_pitch"], (-100.0, 100.0), (-55.0, 55.0)),
        ("wrist_roll", jp["tool_roll"], (-100.0, 100.0), (-170.0, 170.0)),
    )
    for action_key, joint_path, action_range, target_range in axis_specs:
        raw_value = float(action.get(action_key, 0.0))
        source_value = clamp(raw_value, action_range[0], action_range[1])
        requested_target = linear(raw_value, action_range, target_range)
        target, reason = clamp_to_joint_limits(stage, joint_path, requested_target)
        result.targets[joint_path] = target
        if reason or abs(source_value - raw_value) > feedback_tolerance:
            feedback_value = inverse_linear(target, action_range, target_range)
            _merge_feedback(result, f"{action_key}.pos", feedback_value, raw_value, reason or "so101_source_range")
            result.limited = True

    tool_yaw_target, tool_yaw_feedback = tool_yaw_target_from_so101(action, arm_cfg, stage)
    result.targets[jp["tool_yaw"]] = tool_yaw_target
    if tool_yaw_feedback:
        for key, value in tool_yaw_feedback.items():
            raw_value = float(action.get(key.removesuffix(".pos"), 0.0))
            _merge_feedback(result, key, value, raw_value, "tool_yaw_joint_limit")
        result.limited = True

    gripper_value = float(action.get("gripper", 0.0))
    gripper_range = gripper_source_range(arm_cfg)
    gripper_effective = clamp(gripper_value, gripper_range[0], gripper_range[1])
    jaw_requested = linear(gripper_effective, gripper_range, DVRK_JAW_TARGET_RANGE_DEG)
    jaw_left, jaw_left_reason = clamp_to_joint_limits(stage, jp["jaw_left"], jaw_requested)
    jaw_right, jaw_right_reason = clamp_to_joint_limits(stage, jp["jaw_right"], -jaw_requested)
    result.targets[jp["jaw_left"]] = jaw_left
    result.targets[jp["jaw_right"]] = jaw_right
    gripper_hard_source = clamp(gripper_value, SO101_SOURCE_RANGES["gripper"][0], gripper_range[1])
    if jaw_left_reason or jaw_right_reason or abs(gripper_hard_source - gripper_value) > feedback_tolerance:
        _merge_feedback(
            result,
            "gripper.pos",
            inverse_linear(jaw_left, gripper_range, DVRK_JAW_TARGET_RANGE_DEG),
            gripper_value,
            jaw_left_reason or jaw_right_reason or "so101_source_range",
        )
        result.limited = True

    return result


def _merge_feedback(
    result: BidirectionalTargets,
    key: str,
    candidate: float,
    raw_value: float,
    reason: str,
) -> None:
    """Merge feedback on a shared SO-101 source axis.

    Coupled PSM joints can constrain the same leader axis. Pick the candidate
    that moves farther from the current raw leader pose so the returned pose is
    inside all active downstream joint limits.
    """
    existing = result.feedback.get(key)
    if existing is None or abs(float(candidate) - raw_value) > abs(float(existing) - raw_value):
        result.feedback[key] = float(candidate)
    axis = key.removesuffix(".pos")
    existing_reason = result.limit_reasons.get(axis)
    if existing_reason and reason not in existing_reason.split(";"):
        result.limit_reasons[axis] = f"{existing_reason};{reason}"
    else:
        result.limit_reasons[axis] = reason


def tool_yaw_target_from_so101(
    action: dict[str, float],
    arm_cfg: dict[str, Any],
    stage: Any | None = None,
) -> tuple[float, dict[str, float]]:
    jp = arm_cfg["joint_paths"]
    coupling = arm_cfg.get("tool_yaw_coupling")
    if not coupling:
        return clamp_to_joint_limits(stage, jp["tool_yaw"], 0.0)[0], {}

    source_axis = str(coupling.get("source_axis", "wrist_flex")).removesuffix(".pos")
    source_range = _range_from_config(coupling.get("source_range"), SO101_SOURCE_RANGES.get(source_axis, (-100.0, 100.0)))
    target_range = _range_from_config(coupling.get("target_range_deg"), (-35.0, 35.0))
    raw_value = float(action.get(source_axis, 0.0))
    requested_target = linear(raw_value, source_range, target_range)
    target, reason = clamp_to_joint_limits(stage, jp["tool_yaw"], requested_target)
    if reason:
        return target, {f"{source_axis}.pos": inverse_linear(target, source_range, target_range)}
    return target, {}


def _range_from_config(value: Any, fallback: tuple[float, float]) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        return fallback
    return float(value[0]), float(value[1])


def clamp_to_joint_limits(stage: Any | None, joint_path: str, requested: float) -> tuple[float, str | None]:
    if stage is None:
        return requested, None
    prim = stage.GetPrimAtPath(joint_path)
    if not prim:
        return requested, f"missing_joint:{joint_path}"
    lower = _finite_attr(prim, "physics:lowerLimit")
    upper = _finite_attr(prim, "physics:upperLimit")
    if lower is None and upper is None:
        return requested, None
    lo = -math.inf if lower is None else lower
    hi = math.inf if upper is None else upper
    clamped = clamp(requested, lo, hi)
    if abs(clamped - requested) <= 1e-6:
        return clamped, None
    return clamped, f"joint_limit:{joint_path}:{lo:g}:{hi:g}"


def _finite_attr(prim: Any, attr_name: str) -> float | None:
    attr = prim.GetAttribute(attr_name)
    if not attr:
        return None
    value = attr.Get()
    if value is None:
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def feedback_for_side(feedback: dict[str, float], side: str) -> dict[str, float]:
    return {f"{side}_{key}": value for key, value in feedback.items()}


def rate_limit_feedback(
    target_feedback: dict[str, float],
    current_action: dict[str, float],
    max_step: float,
) -> dict[str, float]:
    """Bound feedback commands in SO-101 normalized units per control update."""
    if max_step <= 0:
        return dict(target_feedback)
    limited: dict[str, float] = {}
    for key, target in target_feedback.items():
        current = current_action.get(key.replace("/", ".").removesuffix(".pos"))
        if current is None:
            limited[key] = float(target)
            continue
        delta = float(target) - float(current)
        if abs(delta) <= max_step:
            limited[key] = float(target)
        else:
            limited[key] = float(current) + math.copysign(max_step, delta)
    return limited


def send_teleop_feedback(teleop: Any, feedback: dict[str, float]) -> None:
    if feedback:
        teleop.send_feedback(feedback)


def set_teleop_torque(teleop: Any, enabled: bool) -> bool:
    method_name = "enable_torque" if enabled else "disable_torque"
    method = getattr(teleop, method_name, None)
    if method is None:
        return False
    method()
    return True


def feedback_sides(feedback: dict[str, float]) -> set[str]:
    sides = set()
    for key in feedback:
        normalized = key.replace("/", ".")
        if normalized.startswith(("left.", "left_")):
            sides.add("left")
        elif normalized.startswith(("right.", "right_")):
            sides.add("right")
    return sides


def set_teleop_torque_for_sides(teleop: Any, sides: set[str], enabled: bool) -> bool:
    changed = False
    method_name = "enable_torque" if enabled else "disable_torque"
    method = getattr(teleop, method_name, None)
    if method is not None:
        try:
            method(sides)
            return True
        except TypeError:
            pass
    for side in sorted(sides):
        arm = getattr(teleop, f"{side}_arm", None) or getattr(teleop, f"{side}_so101_leader", None)
        method = getattr(arm, method_name, None)
        if method is not None:
            method()
            changed = True
    if changed:
        return True
    return set_teleop_torque(teleop, enabled)


def set_teleop_servo_profile_for_sides(
    teleop: Any,
    sides: set[str],
    *,
    torque_limit: float | None = None,
    acceleration: float | None = None,
) -> dict[str, Any]:
    """Apply a gentle Feetech servo profile to SO-101 leader motors.

    `Torque_Limit` and `Acceleration` are SRAM registers on STS3215-class
    Feetech motors, so this avoids repeatedly writing persistent PID EEPROM
    registers while still giving us practical stiffness/smoothness controls.
    """
    profile = _servo_profile_values(torque_limit=torque_limit, acceleration=acceleration)
    result: dict[str, Any] = {"applied": {}, "warnings": []}
    if not profile:
        return result
    for side, leader in _leaders_for_sides(teleop, sides):
        bus = getattr(leader, "bus", None) or getattr(leader, "_bus", None)
        label = side or "leader"
        if bus is None or not getattr(bus, "motors", None):
            result["warnings"].append(f"{label}: no SO-101 motor bus available")
            continue
        applied_registers: dict[str, int] = {}
        motors = list(bus.motors)
        for register, value in profile.items():
            values = {motor: value for motor in motors}
            try:
                try:
                    bus.sync_write(register, values, normalize=False)
                except TypeError:
                    bus.sync_write(register, values)
            except Exception as exc:
                result["warnings"].append(f"{label}: {register} not applied: {exc}")
                continue
            applied_registers[register] = value
        if applied_registers:
            result["applied"][label] = applied_registers
    return result


def _servo_profile_values(
    *,
    torque_limit: float | None,
    acceleration: float | None,
) -> dict[str, int]:
    values: dict[str, int] = {}
    if torque_limit is not None:
        values["Torque_Limit"] = int(clamp(float(torque_limit), 0.0, 1000.0))
    if acceleration is not None:
        values["Acceleration"] = int(clamp(float(acceleration), 0.0, 254.0))
    return values


def _leaders_for_sides(teleop: Any, sides: set[str]) -> list[tuple[str | None, Any]]:
    leaders: list[tuple[str | None, Any]] = []
    for side in sorted(sides):
        arm = getattr(teleop, f"{side}_arm", None) or getattr(teleop, f"{side}_so101_leader", None)
        if arm is not None:
            leaders.append((side, arm))
    if leaders:
        return leaders
    return [(None, teleop)]
