#!/usr/bin/env python3
"""Drive a PSM from an SO-101 leader inside a visible Isaac Sim app.

Launch with:
  the LeOnardo extension panel

This script is intended for `isaac-sim.sh --exec`. It does not create a
SimulationApp; Isaac is already running. USD changes are made from Kit's update
callback on the main app thread.
"""

from __future__ import annotations

import json
import inspect
import math
import os
import site
import sys
from pathlib import Path
from typing import Any

from suture_grasp_runtime import SutureGraspRuntime
from suture_contact_runtime import SutureContactRuntime
from suture_deformable_runtime import SutureDeformableRuntime
from suture_pull_through_runtime import SuturePullThroughRuntime
from suture_stitch_runtime import SutureStitchRuntime
from suture_task_runtime import SutureTaskRuntime
from training_task_runtime import TrainingTaskRuntime
from workspace_contact_runtime import WorkspaceContactRuntime
from leonardo_materials import apply_configured_psm_material_mode, material_mode_from_config, normalize_material_mode
from leonardo_view_presets import apply_leonardo_view_stage
from preflight_so101_limit_feedback import run_limit_feedback_preflight
from so101_dvrk_bidirectional import (
    alignment_guard_reasons,
    bidirectional_targets_from_so101,
    clamp_to_joint_limits,
    feedback_from_so101_action,
    feedback_sides,
    feedback_for_side,
    normalize_action,
    psm_targets_from_so101,
    rate_limit_feedback,
    send_teleop_feedback,
    set_teleop_servo_profile_for_sides,
    set_teleop_torque_for_sides,
    so101_action_from_psm_drive_targets,
    split_raw_action,
)

def _find_release_root() -> Path:
    for parent in Path(__file__).resolve().parents:
        if (parent / "configs" / "so101_dvrk_mapping.yaml").exists():
            return parent
    raise RuntimeError("Could not locate LeOnardo release root.")

ROOT = _find_release_root()
optional_lerobot_src = os.environ.get("LEONARDO_LEROBOT_SRC")
python_paths = [site.getusersitepackages()]
if optional_lerobot_src:
    python_paths.insert(0, optional_lerobot_src)
for p in python_paths:
    if p not in sys.path:
        sys.path.insert(0, p)

_STATE: dict[str, Any] = {}
_STATUS: dict[str, Any] = {
    "running": False,
    "tick": 0,
    "message": "Bridge not started.",
}
_MONITOR_STATE: dict[str, Any] = {}
_MONITOR_STATUS: dict[str, Any] = {
    "running": False,
    "tick": 0,
    "message": "Leader monitor not started.",
}
DEFAULT_LEADER_INPUT_EPSILON = 0.02
DEFAULT_LEADER_INPUT_STALE_TICKS = 90


class _NoopState:
    def __init__(self, **values: Any) -> None:
        self.values = dict(values)

    def to_dict(self) -> dict[str, Any]:
        return dict(self.values)


class _NoopRuntime:
    def __init__(self, **state: Any) -> None:
        self.state = _NoopState(**state)

    def update(self, *_args: Any, **_kwargs: Any) -> _NoopState:
        return self.state

    def start(self) -> _NoopState:
        return self.state

    def stop(self) -> None:
        pass

    def release_all(self) -> None:
        pass


def load_yaml(path: Path) -> dict[str, Any]:
    import yaml

    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _as_bool(value: Any, default: bool = False) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    return str(value).lower() not in {"0", "false", "no", "off"}


def _set_status(**kwargs: Any) -> None:
    _STATUS.update(kwargs)


def _set_monitor_status(**kwargs: Any) -> None:
    _MONITOR_STATUS.update(kwargs)


def get_bridge_status() -> dict[str, Any]:
    """Return a JSON-friendly snapshot for the Isaac UI extension."""
    status = dict(_STATUS)
    status["leader_monitor"] = dict(_MONITOR_STATUS)
    if _STATE.get("subscription") is not None:
        status.update(
            running=True,
            side=_STATE.get("side"),
            tick=_STATE.get("tick", 0),
            scene=str(_STATE.get("scene_path", "")),
            scene_id=_STATE.get("scene_id"),
            task_scene=_STATE.get("task_scene", {}),
            material_mode=_STATE.get("material_mode"),
            material_message=_STATE.get("material_message"),
            view_preset=_STATE.get("view_preset"),
            connect_calibrate=bool(_STATE.get("connect_calibrate", False)),
            teleop_calibrated=dict(_STATE.get("teleop_calibrated", {})),
            monitor_handoff=bool(_STATE.get("monitor_handoff", False)),
            motion_feedback_profile=_STATE.get("motion_feedback_profile", {}),
            alignment=_STATE.get("alignment_status", {}),
            leader_hold_active_sides=sorted(_STATE.get("leader_hold_active_sides", set())),
            leader_hold_targets=dict(_STATE.get("leader_hold_targets", {})),
            leader_input=dict(_STATE.get("leader_input_status", {})),
            gripper_closed_value=_STATE.get("gripper_closed_value"),
            limit_feedback_enabled=bool(_STATE.get("limit_feedback_enabled", False)),
            limit_feedback_active_sides=sorted(_STATE.get("limit_feedback_active_sides", set())),
            workspace_contact_active_sides=sorted(_STATE.get("workspace_contact_active_sides", set())),
            manual_controls=dict(_STATE.get("manual_controls", {})),
        )
    return status


def is_bridge_running() -> bool:
    return _STATE.get("subscription") is not None


def is_leader_monitor_running() -> bool:
    return bool(_MONITOR_STATE.get("running", False))


def _connect_calibrate_from_config(cfg: dict[str, Any], override: bool | None = None) -> bool:
    if override is not None:
        return bool(override)
    return _as_bool(cfg.get("teleoperation", {}).get("connect_calibrate"), False)


def _connect_teleop(teleop: Any, *, allow_calibration: bool) -> None:
    """Connect LeRobot teleoperators without surprise interactive prompts."""
    connect = getattr(teleop, "connect")
    try:
        if "calibrate" in inspect.signature(connect).parameters:
            connect(calibrate=bool(allow_calibration))
            return
    except (TypeError, ValueError):
        pass
    connect()


def _teleop_calibration_status(teleop: Any) -> dict[str, Any]:
    status: dict[str, Any] = {}
    value = getattr(teleop, "is_calibrated", None)
    if value is not None:
        status["all"] = bool(value)
    for attr, side in (
        ("left_arm", "left"),
        ("right_arm", "right"),
        ("left_so101_leader", "left"),
        ("right_so101_leader", "right"),
    ):
        arm = getattr(teleop, attr, None)
        if arm is not None and hasattr(arm, "is_calibrated"):
            status[side] = bool(getattr(arm, "is_calibrated"))
    return status


def apply_teleop_overrides(
    cfg: dict[str, Any],
    active_side: str,
    *,
    port: str | None = None,
    leader_id: str | None = None,
    left_port: str | None = None,
    right_port: str | None = None,
    left_leader_id: str | None = None,
    right_leader_id: str | None = None,
) -> None:
    overrides = {
        "left": {"port": left_port, "id": left_leader_id},
        "right": {"port": right_port, "id": right_leader_id},
    }
    for side in ("left", "right"):
        tele_cfg = cfg["teleoperation"][f"{side}_so101"]
        for key, value in overrides[side].items():
            if value:
                tele_cfg[key] = value
    if active_side != "both":
        tele_cfg = cfg["teleoperation"][f"{active_side}_so101"]
        if port:
            tele_cfg["port"] = port
        if leader_id:
            tele_cfg["id"] = leader_id


def apply_teleop_env_overrides(cfg: dict[str, Any], active_side: str) -> None:
    apply_teleop_overrides(
        cfg,
        active_side,
        port=os.environ.get("SO101_DVRK_PORT"),
        leader_id=os.environ.get("SO101_DVRK_LEADER_ID"),
        left_port=os.environ.get("SO101_DVRK_LEFT_PORT"),
        right_port=os.environ.get("SO101_DVRK_RIGHT_PORT"),
        left_leader_id=os.environ.get("SO101_DVRK_LEFT_LEADER_ID"),
        right_leader_id=os.environ.get("SO101_DVRK_RIGHT_LEADER_ID"),
    )


def active_sides_for(side: str) -> tuple[str, ...]:
    return ("left", "right") if side == "both" else (side,)


def _scene_usd_key(value: Any) -> str:
    return str(value or "").replace("\\", "/").strip()


def task_scene_entries(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    entries = cfg.get("task_scenes") or []
    if not entries:
        entries = [
            {
                "id": "suture",
                "label": "Suturing phantom",
                "usd": cfg["scene"]["usd"],
                "suture_runtime": True,
                "runtime_grasp": True,
            }
        ]
    return [dict(entry) for entry in entries]


def default_task_scene_index(cfg: dict[str, Any]) -> int:
    entries = task_scene_entries(cfg)
    configured = _scene_usd_key(cfg.get("scene", {}).get("usd"))
    if not configured:
        return 0
    for index, entry in enumerate(entries):
        if _scene_usd_key(entry.get("usd")) == configured:
            return index
    return 0


def task_scene_entry(cfg: dict[str, Any], scene_id: str | None = None) -> dict[str, Any]:
    entries = task_scene_entries(cfg)
    if scene_id:
        for entry in entries:
            if str(entry.get("id", "")) == str(scene_id):
                return entry
        known = ", ".join(str(entry.get("id", "")) for entry in entries)
        raise ValueError(f"Unknown task scene id {scene_id!r}; known scene ids: {known}")
    configured = _scene_usd_key(cfg.get("scene", {}).get("usd"))
    if configured:
        for entry in entries:
            if _scene_usd_key(entry.get("usd")) == configured:
                return entry
        fallback = dict(entries[0]) if entries else {}
        fallback.update(
            id="configured",
            label="Configured scene",
            usd=configured,
            runtime_grasp=bool(fallback.get("runtime_grasp", True)),
            suture_runtime=bool(fallback.get("suture_runtime", False)),
        )
        return fallback
    return entries[0]


def scene_path_from_config(
    cfg: dict[str, Any],
    cfg_path: Path,
    *,
    scene_id: str | None = None,
    scene_path_override: str | Path | None = None,
) -> Path:
    if scene_path_override:
        path = Path(scene_path_override).expanduser()
        return path if path.is_absolute() else (cfg_path.parent / path).resolve()
    entry = task_scene_entry(cfg, scene_id)
    return (cfg_path.parent / str(entry.get("usd", cfg["scene"]["usd"]))).resolve()


def apply_task_scene_runtime_overrides(cfg: dict[str, Any], entry: dict[str, Any]) -> None:
    cfg["_active_task_scene"] = dict(entry)
    usd = entry.get("usd")
    if usd:
        cfg.setdefault("scene", {})["usd"] = str(usd)
    grasp_roots = entry.get("grasp_roots")
    if grasp_roots:
        grasp_cfg = cfg.setdefault("suture_task", {}).setdefault("runtime_grasp", {})
        grasp_cfg["needle_roots"] = list(grasp_roots)


def apply_gripper_closed_override(cfg: dict[str, Any], active_side: str, closed_value: float | None) -> float | None:
    if closed_value is None:
        gripper_cfg = cfg.get("teleoperation", {}).get("gripper", {})
        configured = gripper_cfg.get("closed_value")
        if configured is None:
            return None
        closed_value = float(configured)
    closed_value = float(closed_value)
    for side in active_sides_for(active_side):
        gripper_source = cfg["arms"][side].setdefault("gripper_source", {})
        gripper_source["closed_value"] = closed_value
        gripper_source.setdefault("open_value", 100.0)
    return closed_value


def stop_bridge(*, disconnect: bool = True, stop_timeline: bool = False, reason: str = "Bridge stopped.") -> None:
    state = _STATE
    sub = state.pop("subscription", None)
    if sub is not None:
        sub.unsubscribe()
    grasp_runtime = state.get("grasp_runtime")
    if grasp_runtime is not None:
        grasp_runtime.release_all()
    contact_runtime = state.get("contact_runtime")
    if contact_runtime is not None:
        contact_runtime.stop()
    workspace_contact_runtime = state.get("workspace_contact_runtime")
    if workspace_contact_runtime is not None:
        workspace_contact_runtime.stop()
    teleop = state.get("teleop")
    if teleop is not None:
        set_teleop_torque_for_sides(teleop, {"left", "right"}, False)
        if disconnect:
            teleop.disconnect()
    timeline = state.get("timeline")
    if stop_timeline and timeline is not None:
        timeline.stop()
    state.clear()
    _set_status(
        running=False,
        tick=0,
        message=reason,
        limit_feedback_active_sides=[],
        leader_hold_active_sides=[],
        leader_hold_targets={},
        monitor_handoff=False,
    )


def start_leader_monitor(
    *,
    side: str = "left",
    config_path: str | Path | None = None,
    connect_calibrate: bool | None = None,
    use_env_overrides: bool = False,
    port: str | None = None,
    leader_id: str | None = None,
    left_port: str | None = None,
    right_port: str | None = None,
    left_leader_id: str | None = None,
    right_leader_id: str | None = None,
    subscribe: bool = True,
) -> dict[str, Any]:
    """Read SO-101 leader motion without driving a PSM or enabling torque."""
    if side not in ("left", "right", "both"):
        raise ValueError("side must be left, right, or both")
    if is_bridge_running():
        raise RuntimeError("Stop the bridge before starting the leader monitor.")
    if is_leader_monitor_running():
        stop_leader_monitor(reason="Leader monitor restarted.")

    cfg_path = Path(config_path or ROOT / "configs" / "so101_dvrk_mapping.yaml")
    cfg = load_yaml(cfg_path)
    if use_env_overrides:
        apply_teleop_env_overrides(cfg, side)
    apply_teleop_overrides(
        cfg,
        side,
        port=port,
        leader_id=leader_id,
        left_port=left_port,
        right_port=right_port,
        left_leader_id=left_leader_id,
        right_leader_id=right_leader_id,
    )
    allow_calibration = _connect_calibrate_from_config(cfg, connect_calibrate)

    if side == "both":
        teleop = make_bimanual_teleoperator(cfg)
    else:
        tele_cfg = cfg["teleoperation"][f"{side}_so101"]
        teleop = make_teleoperator(port=tele_cfg["port"], leader_id=tele_cfg["id"])
    _connect_teleop(teleop, allow_calibration=allow_calibration)
    active_sides = active_sides_for(side)
    set_teleop_torque_for_sides(teleop, set(active_sides), False)

    subscription = None
    if subscribe:
        import omni.kit.app

        subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            _on_monitor_update,
            name="so101-leader-monitor",
        )
    _MONITOR_STATE.update(
        running=True,
        cfg=cfg,
        side=side,
        active_sides=active_sides,
        teleop=teleop,
        subscription=subscription,
        tick=0,
        baseline={},
        last_actions={},
        last_deltas={},
        last_sample_deltas={},
        motion_epsilon=float(
            cfg.get("teleoperation", {})
            .get("leader_input", {})
            .get("change_epsilon", DEFAULT_LEADER_INPUT_EPSILON)
        ),
        monitor_hold_active_sides=set(),
        monitor_hold_targets={},
        connect_calibrate=allow_calibration,
        teleop_calibrated=_teleop_calibration_status(teleop),
    )
    actions = _read_monitor_actions(_MONITOR_STATE)
    _MONITOR_STATE["baseline"] = actions
    _MONITOR_STATE["last_actions"] = actions
    _MONITOR_STATE["last_deltas"] = _monitor_deltas(actions, actions)
    _set_monitor_status(
        running=True,
        tick=0,
        side=side,
        active_sides=list(active_sides),
        connect_calibrate=allow_calibration,
        teleop_calibrated=_MONITOR_STATE["teleop_calibrated"],
        last_actions=actions,
        raw_action_keys=list(_MONITOR_STATE.get("last_raw_action_keys", [])),
        empty_action_sides=list(_MONITOR_STATE.get("last_empty_action_sides", [])),
        baseline=actions,
        deltas=_MONITOR_STATE["last_deltas"],
        peak_abs_delta=0.0,
        sample_deltas={},
        sample_peak_abs_delta=0.0,
        moving=False,
        motion_epsilon=_MONITOR_STATE["motion_epsilon"],
        monitor_hold_active_sides=[],
        monitor_hold_targets={},
        message=_monitor_message(_MONITOR_STATE, f"Leader monitor running for {_leader_label(cfg, side)}."),
        last_error="",
    )
    return get_bridge_status()


def stop_leader_monitor(*, disconnect: bool = True, reason: str = "Leader monitor stopped.") -> dict[str, Any]:
    sub = _MONITOR_STATE.pop("subscription", None)
    if sub is not None and hasattr(sub, "unsubscribe"):
        sub.unsubscribe()
    teleop = _MONITOR_STATE.get("teleop")
    active_sides = set(_MONITOR_STATE.get("active_sides") or active_sides_for(_MONITOR_STATE.get("side", "left")))
    if teleop is not None:
        set_teleop_torque_for_sides(teleop, active_sides, False)
        if disconnect and hasattr(teleop, "disconnect"):
            teleop.disconnect()
    _MONITOR_STATE.clear()
    _set_monitor_status(
        running=False,
        tick=0,
        last_actions={},
        baseline={},
        deltas={},
        peak_abs_delta=0.0,
        sample_deltas={},
        sample_peak_abs_delta=0.0,
        moving=False,
        motion_epsilon=DEFAULT_LEADER_INPUT_EPSILON,
        monitor_hold_active_sides=[],
        monitor_hold_targets={},
        raw_action_keys=[],
        empty_action_sides=[],
        connect_calibrate=False,
        teleop_calibrated={},
        message=reason,
    )
    return get_bridge_status()


def zero_leader_monitor() -> dict[str, Any]:
    if not is_leader_monitor_running():
        raise RuntimeError("Leader monitor is not running.")
    actions = _read_monitor_actions(_MONITOR_STATE)
    _MONITOR_STATE["baseline"] = actions
    _MONITOR_STATE["last_actions"] = actions
    _MONITOR_STATE["last_deltas"] = _monitor_deltas(actions, actions)
    _set_monitor_status(
        running=True,
        tick=_MONITOR_STATE.get("tick", 0),
        last_actions=actions,
        raw_action_keys=list(_MONITOR_STATE.get("last_raw_action_keys", [])),
        empty_action_sides=list(_MONITOR_STATE.get("last_empty_action_sides", [])),
        baseline=actions,
        deltas=_MONITOR_STATE["last_deltas"],
        peak_abs_delta=0.0,
        sample_deltas={},
        sample_peak_abs_delta=0.0,
        moving=False,
        motion_epsilon=_MONITOR_STATE.get("motion_epsilon", DEFAULT_LEADER_INPUT_EPSILON),
        monitor_hold_active_sides=sorted(_MONITOR_STATE.get("monitor_hold_active_sides", set())),
        monitor_hold_targets=dict(_MONITOR_STATE.get("monitor_hold_targets", {})),
        message=_monitor_message(_MONITOR_STATE, "Leader monitor zeroed at current pose."),
    )
    return get_bridge_status()


def hold_monitor_current_pose() -> dict[str, Any]:
    """Enable low-stiffness leader torque from monitor mode without driving PSMs."""
    if not is_leader_monitor_running():
        raise RuntimeError("Leader monitor is not running.")
    state = _MONITOR_STATE
    active_sides = tuple(state.get("active_sides") or active_sides_for(state["side"]))
    actions = _read_monitor_actions(state)
    command = _hold_feedback_command(state, actions, active_sides)
    if not command:
        _set_monitor_status(
            monitor_hold_active_sides=sorted(state.get("monitor_hold_active_sides", set())),
            message="Leader monitor hold refused: no readable leader pose.",
        )
        return get_bridge_status()
    profile = state.get("cfg", {}).get("teleoperation", {}).get("motion_feedback", {})
    set_teleop_servo_profile_for_sides(
        state["teleop"],
        set(active_sides),
        torque_limit=profile.get("servo_torque_limit"),
        acceleration=profile.get("servo_acceleration"),
    )
    send_teleop_feedback(state["teleop"], command)
    set_teleop_torque_for_sides(state["teleop"], set(active_sides), True)
    state["monitor_hold_active_sides"] = set(active_sides)
    state["monitor_hold_targets"] = dict(command)
    state["last_actions"] = actions
    _set_monitor_status(
        running=True,
        tick=state.get("tick", 0),
        last_actions=actions,
        raw_action_keys=list(state.get("last_raw_action_keys", [])),
        empty_action_sides=list(state.get("last_empty_action_sides", [])),
        monitor_hold_active_sides=sorted(state["monitor_hold_active_sides"]),
        monitor_hold_targets=dict(state["monitor_hold_targets"]),
        message="Leader monitor soft hold enabled at current pose.",
    )
    return get_bridge_status()


def release_monitor_servos(reason: str = "Leader monitor servos released.") -> dict[str, Any]:
    if not is_leader_monitor_running():
        raise RuntimeError("Leader monitor is not running.")
    state = _MONITOR_STATE
    active_sides = set(state.get("monitor_hold_active_sides") or state.get("active_sides") or active_sides_for(state["side"]))
    set_teleop_torque_for_sides(state["teleop"], active_sides, False)
    state["monitor_hold_active_sides"] = set()
    state["monitor_hold_targets"] = {}
    _set_monitor_status(
        monitor_hold_active_sides=[],
        monitor_hold_targets={},
        message=reason,
    )
    return get_bridge_status()


def poll_leader_monitor() -> dict[str, Any]:
    if not is_leader_monitor_running():
        raise RuntimeError("Leader monitor is not running.")
    _poll_leader_monitor()
    return get_bridge_status()


def _teleop_identity(cfg: dict[str, Any], active_sides: tuple[str, ...]) -> dict[str, dict[str, str]]:
    identity: dict[str, dict[str, str]] = {}
    tele_cfg = cfg.get("teleoperation", {})
    for side in active_sides:
        side_cfg = tele_cfg.get(f"{side}_so101", {})
        identity[side] = {
            "port": str(side_cfg.get("port", "")),
            "id": str(side_cfg.get("id", "")),
        }
    return identity


def _take_compatible_leader_monitor(
    cfg: dict[str, Any],
    side: str,
    active_sides: tuple[str, ...],
    *,
    allow_calibration: bool,
) -> dict[str, Any] | None:
    """Reuse a running monitor connection when Start targets the same leaders."""
    if not is_leader_monitor_running():
        return None
    monitor_sides = tuple(_MONITOR_STATE.get("active_sides") or active_sides_for(_MONITOR_STATE.get("side", "left")))
    monitor_cfg = _MONITOR_STATE.get("cfg", {})
    compatible = (
        _MONITOR_STATE.get("side") == side
        and monitor_sides == tuple(active_sides)
        and bool(_MONITOR_STATE.get("connect_calibrate", False)) == bool(allow_calibration)
        and _teleop_identity(monitor_cfg, monitor_sides) == _teleop_identity(cfg, active_sides)
    )
    if not compatible:
        return None

    sub = _MONITOR_STATE.pop("subscription", None)
    if sub is not None and hasattr(sub, "unsubscribe"):
        sub.unsubscribe()
    handoff = {
        "teleop": _MONITOR_STATE.get("teleop"),
        "teleop_calibrated": dict(_MONITOR_STATE.get("teleop_calibrated", {})),
        "leader_hold_active_sides": set(_MONITOR_STATE.get("monitor_hold_active_sides", set())),
        "leader_hold_targets": dict(_MONITOR_STATE.get("monitor_hold_targets", {})),
        "last_actions": dict(_MONITOR_STATE.get("last_actions", {})),
        "message": "Reused running leader monitor for bridge start.",
    }
    _MONITOR_STATE.clear()
    _set_monitor_status(
        running=False,
        tick=0,
        last_actions={},
        baseline={},
        deltas={},
        peak_abs_delta=0.0,
        sample_deltas={},
        sample_peak_abs_delta=0.0,
        moving=False,
        motion_epsilon=DEFAULT_LEADER_INPUT_EPSILON,
        monitor_hold_active_sides=[],
        monitor_hold_targets={},
        raw_action_keys=[],
        empty_action_sides=[],
        connect_calibrate=False,
        teleop_calibrated={},
        message="Leader monitor handed off to bridge.",
    )
    return handoff


def _leader_label(cfg: dict[str, Any], side: str) -> str:
    if side == "both":
        left = cfg["teleoperation"]["left_so101"]
        right = cfg["teleoperation"]["right_so101"]
        return f"bimanual SO-101 leaders ({left['id']} on {left['port']}, {right['id']} on {right['port']})"
    tele_cfg = cfg["teleoperation"][f"{side}_so101"]
    return f"SO-101 leader {tele_cfg['id']} on {tele_cfg['port']}"


MANUAL_CONTROL_DEFAULTS = {"tool_yaw_deg": 0.0, "base_pitch_deg": 0.0, "y_offset_m": 0.0}


def _normalized_manual_controls(raw_controls: Any) -> dict[str, dict[str, float]]:
    controls: dict[str, dict[str, float]] = {}
    raw = raw_controls if isinstance(raw_controls, dict) else {}
    for side in ("left", "right"):
        side_raw = raw.get(side) if isinstance(raw.get(side), dict) else raw
        controls[side] = {
            key: float(side_raw.get(key, default)) if isinstance(side_raw, dict) else float(default)
            for key, default in MANUAL_CONTROL_DEFAULTS.items()
        }
    return controls


def _set_manual_control_value(
    controls: dict[str, dict[str, float]],
    side: str,
    key: str,
    value: float | None,
) -> None:
    if value is None:
        return
    controls.setdefault(side, dict(MANUAL_CONTROL_DEFAULTS))[key] = float(value)


def _set_manual_control_value_for_all(
    controls: dict[str, dict[str, float]],
    key: str,
    value: float | None,
) -> None:
    if value is None:
        return
    for side in ("left", "right"):
        _set_manual_control_value(controls, side, key, value)


def _manual_controls_for_side(state: dict[str, Any], side: str) -> dict[str, float]:
    return _normalized_manual_controls(state.get("manual_controls", {})).get(side, dict(MANUAL_CONTROL_DEFAULTS))


def start_bridge(
    *,
    side: str = "left",
    config_path: str | Path | None = None,
    scene_id: str | None = None,
    scene_path_override: str | Path | None = None,
    connect_calibrate: bool | None = None,
    use_env_overrides: bool = False,
    port: str | None = None,
    leader_id: str | None = None,
    left_port: str | None = None,
    right_port: str | None = None,
    left_leader_id: str | None = None,
    right_leader_id: str | None = None,
    limit_feedback_enabled: bool | None = None,
    require_limit_preflight: bool | None = None,
    limit_feedback_every: int | None = None,
    limit_feedback_max_step: float | None = None,
    limit_feedback_torque_limit: float | None = None,
    limit_feedback_acceleration: float | None = None,
    preflight_max_ticks: int | None = None,
    align_leader_on_start: bool | None = None,
    alignment_max_step: float | None = None,
    alignment_max_ticks: int | None = None,
    alignment_tolerance: float | None = None,
    alignment_max_delta: float | None = None,
    alignment_block_extreme_targets: bool | None = None,
    alignment_extreme_margin: float | None = None,
    alignment_hold_after_completion: bool | None = None,
    gripper_closed_value: float | None = None,
    manual_tool_yaw_deg: float | None = None,
    manual_base_pitch_deg: float | None = None,
    manual_y_offset_m: float | None = None,
    manual_left_tool_yaw_deg: float | None = None,
    manual_left_base_pitch_deg: float | None = None,
    manual_left_y_offset_m: float | None = None,
    manual_right_tool_yaw_deg: float | None = None,
    manual_right_base_pitch_deg: float | None = None,
    manual_right_y_offset_m: float | None = None,
    psm_material_mode: str | None = None,
    print_every: int | None = None,
    open_stage: bool = True,
    play_timeline: bool = True,
) -> dict[str, Any]:
    """Start the in-app SO-101 to dVRK bridge from a script or extension."""
    import omni.kit.app
    import omni.usd
    from omni.timeline import get_timeline_interface

    if side not in ("left", "right", "both"):
        raise ValueError("side must be left, right, or both")
    if is_bridge_running():
        stop_bridge(reason="Bridge restarted.")

    cfg_path = Path(config_path or ROOT / "configs" / "so101_dvrk_mapping.yaml")
    cfg = load_yaml(cfg_path)
    if use_env_overrides:
        apply_teleop_env_overrides(cfg, side)
    apply_teleop_overrides(
        cfg,
        side,
        port=port,
        leader_id=leader_id,
        left_port=left_port,
        right_port=right_port,
        left_leader_id=left_leader_id,
        right_leader_id=right_leader_id,
    )
    selected_task_scene = task_scene_entry(cfg, scene_id)
    apply_task_scene_runtime_overrides(cfg, selected_task_scene)
    gripper_closed_value = apply_gripper_closed_override(cfg, side, gripper_closed_value)

    limit_feedback_cfg = cfg.get("teleoperation", {}).get("limit_feedback", {})
    motion_feedback_cfg = cfg.get("teleoperation", {}).get("motion_feedback", {})
    leader_input_cfg = cfg.get("teleoperation", {}).get("leader_input", {})
    manual_control_cfg = cfg.get("teleoperation", {}).get("manual_control", {})
    manual_controls = _normalized_manual_controls(manual_control_cfg)
    _set_manual_control_value_for_all(manual_controls, "tool_yaw_deg", manual_tool_yaw_deg)
    _set_manual_control_value_for_all(manual_controls, "base_pitch_deg", manual_base_pitch_deg)
    _set_manual_control_value_for_all(manual_controls, "y_offset_m", manual_y_offset_m)
    _set_manual_control_value(manual_controls, "left", "tool_yaw_deg", manual_left_tool_yaw_deg)
    _set_manual_control_value(manual_controls, "left", "base_pitch_deg", manual_left_base_pitch_deg)
    _set_manual_control_value(manual_controls, "left", "y_offset_m", manual_left_y_offset_m)
    _set_manual_control_value(manual_controls, "right", "tool_yaw_deg", manual_right_tool_yaw_deg)
    _set_manual_control_value(manual_controls, "right", "base_pitch_deg", manual_right_base_pitch_deg)
    _set_manual_control_value(manual_controls, "right", "y_offset_m", manual_right_y_offset_m)
    allow_calibration = _connect_calibrate_from_config(cfg, connect_calibrate)
    limit_feedback_enabled = (
        bool(limit_feedback_cfg.get("enabled", True))
        if limit_feedback_enabled is None
        else bool(limit_feedback_enabled)
    )
    require_limit_preflight = (
        bool(limit_feedback_cfg.get("require_preflight", True))
        if require_limit_preflight is None
        else bool(require_limit_preflight)
    )
    limit_feedback_every = max(
        1,
        int(limit_feedback_every if limit_feedback_every is not None else limit_feedback_cfg.get("every_n_ticks", 3)),
    )
    limit_feedback_max_step = float(
        limit_feedback_max_step
        if limit_feedback_max_step is not None
        else limit_feedback_cfg.get("max_step_per_update", 12.0)
    )
    if limit_feedback_torque_limit is None:
        configured = motion_feedback_cfg.get("servo_torque_limit")
        limit_feedback_torque_limit = None if configured is None else float(configured)
    if limit_feedback_acceleration is None:
        configured = motion_feedback_cfg.get("servo_acceleration")
        limit_feedback_acceleration = None if configured is None else float(configured)
    align_leader_on_start = (
        bool(motion_feedback_cfg.get("align_on_start", False))
        if align_leader_on_start is None
        else bool(align_leader_on_start)
    )
    alignment_max_step = float(
        alignment_max_step
        if alignment_max_step is not None
        else motion_feedback_cfg.get("align_max_step_per_update", 2.0)
    )
    alignment_max_ticks = int(
        alignment_max_ticks if alignment_max_ticks is not None else motion_feedback_cfg.get("align_max_ticks", 120)
    )
    alignment_tolerance = float(
        alignment_tolerance
        if alignment_tolerance is not None
        else motion_feedback_cfg.get("align_settle_tolerance", 1.0)
    )
    alignment_max_delta = float(
        alignment_max_delta
        if alignment_max_delta is not None
        else motion_feedback_cfg.get("align_max_delta_per_axis", 18.0)
    )
    alignment_block_extreme_targets = (
        bool(motion_feedback_cfg.get("align_block_extreme_targets", True))
        if alignment_block_extreme_targets is None
        else bool(alignment_block_extreme_targets)
    )
    alignment_extreme_margin = float(
        alignment_extreme_margin
        if alignment_extreme_margin is not None
        else motion_feedback_cfg.get("align_extreme_margin", 5.0)
    )
    alignment_hold_after_completion = (
        bool(motion_feedback_cfg.get("align_hold_after_completion", True))
        if alignment_hold_after_completion is None
        else bool(alignment_hold_after_completion)
    )
    release_hold_on_operator_motion = bool(motion_feedback_cfg.get("release_hold_on_operator_motion", True))
    preflight_max_ticks = int(preflight_max_ticks or limit_feedback_cfg.get("preflight_max_ticks", 40))
    print_every = int(print_every or 30)
    active_sides = active_sides_for(side)
    monitor_handoff = _take_compatible_leader_monitor(
        cfg,
        side,
        active_sides,
        allow_calibration=allow_calibration,
    )
    if monitor_handoff is None and is_leader_monitor_running():
        stop_leader_monitor(reason="Leader monitor stopped before starting bridge.")
    scene_path = scene_path_from_config(
        cfg,
        cfg_path,
        scene_id=scene_id,
        scene_path_override=scene_path_override,
    )

    context = omni.usd.get_context()
    if open_stage or context.get_stage() is None:
        if not context.open_stage(str(scene_path)):
            raise RuntimeError(f"Could not open stage: {scene_path}")
    stage = context.get_stage()
    view_preset = apply_leonardo_view_stage(stage)
    material_mode = normalize_material_mode(psm_material_mode) if psm_material_mode else material_mode_from_config(cfg)
    material_message = apply_configured_psm_material_mode(stage, cfg, material_mode)
    if limit_feedback_enabled and require_limit_preflight:
        preflight = run_limit_feedback_preflight(
            cfg,
            scene_path,
            stage=stage,
            sides=active_sides,
            max_ticks=preflight_max_ticks,
        )
        if not preflight["ok"]:
            raise RuntimeError(f"SO-101 limit-feedback preflight failed: {preflight['failures']}")
        print(f"SO-101 limit-feedback preflight ok for {', '.join(active_sides)}")

    if monitor_handoff is not None:
        teleop = monitor_handoff["teleop"]
        teleop_calibrated = dict(monitor_handoff.get("teleop_calibrated", {}))
    else:
        if side == "both":
            teleop = make_bimanual_teleoperator(cfg)
        else:
            tele_cfg = cfg["teleoperation"][f"{side}_so101"]
            teleop = make_teleoperator(port=tele_cfg["port"], leader_id=tele_cfg["id"])
        _connect_teleop(teleop, allow_calibration=allow_calibration)
        teleop_calibrated = _teleop_calibration_status(teleop)

    timeline = get_timeline_interface()
    play_timeline_pending = bool(play_timeline and align_leader_on_start)
    if play_timeline and not play_timeline_pending:
        timeline.play()
    runtime_grasp_enabled = bool(selected_task_scene.get("runtime_grasp", True))
    suture_runtime_enabled = bool(selected_task_scene.get("suture_runtime", True))
    grasp_runtime = make_grasp_runtime(stage, cfg) if runtime_grasp_enabled else _NoopRuntime(enabled=False)
    if suture_runtime_enabled:
        task_runtime = make_task_runtime(stage, cfg, grasp_runtime)
        stitch_runtime = make_stitch_runtime(stage, cfg)
        pull_through_runtime = make_pull_through_runtime(stage, cfg)
        deformable_runtime = make_deformable_runtime(stage, cfg)
        contact_runtime = make_contact_runtime(stage, cfg)
    else:
        task_runtime = make_training_task_runtime(stage, cfg, grasp_runtime)
        stitch_runtime = _NoopRuntime(enabled=False)
        pull_through_runtime = _NoopRuntime(enabled=False)
        deformable_runtime = _NoopRuntime(enabled=False)
        contact_runtime = _NoopRuntime(enabled=False)
    workspace_contact_runtime = make_workspace_contact_runtime(stage, cfg, active_sides)

    app = omni.kit.app.get_app()
    subscription = app.get_update_event_stream().create_subscription_to_pop(on_update, name="so101-dvrk-bridge")
    _STATE.update(
        cfg=cfg,
        side=side,
        active_sides=active_sides,
        stage=stage,
        scene_path=scene_path,
        scene_id=selected_task_scene.get("id"),
        task_scene=dict(selected_task_scene),
        material_mode=material_mode,
        material_message=material_message,
        view_preset=view_preset,
        teleop=teleop,
        connect_calibrate=allow_calibration,
        teleop_calibrated=teleop_calibrated,
        grasp_runtime=grasp_runtime,
        task_runtime=task_runtime,
        stitch_runtime=stitch_runtime,
        pull_through_runtime=pull_through_runtime,
        deformable_runtime=deformable_runtime,
        contact_runtime=contact_runtime,
        workspace_contact_runtime=workspace_contact_runtime,
        timeline=timeline,
        subscription=subscription,
        print_every=print_every,
        limit_feedback_enabled=limit_feedback_enabled,
        limit_feedback_every=limit_feedback_every,
        limit_feedback_max_step=limit_feedback_max_step,
        motion_feedback_profile={
            "servo_torque_limit": limit_feedback_torque_limit,
            "servo_acceleration": limit_feedback_acceleration,
            "alignment_max_step": alignment_max_step,
            "alignment_max_ticks": alignment_max_ticks,
            "alignment_tolerance": alignment_tolerance,
            "alignment_max_delta": alignment_max_delta,
            "alignment_block_extreme_targets": alignment_block_extreme_targets,
            "alignment_extreme_margin": alignment_extreme_margin,
            "alignment_hold_after_completion": alignment_hold_after_completion,
            "release_hold_on_operator_motion": release_hold_on_operator_motion,
        },
        gripper_closed_value=gripper_closed_value,
        manual_controls=manual_controls,
        manual_y_base_translates={},
        limit_feedback_active_sides=set(),
        workspace_contact_active_sides=set(),
        last_safe_targets_by_side={},
        leader_hold_active_sides=set(monitor_handoff.get("leader_hold_active_sides", set())) if monitor_handoff else set(),
        leader_hold_targets=dict(monitor_handoff.get("leader_hold_targets", {})) if monitor_handoff else {},
        monitor_handoff=bool(monitor_handoff),
        alignment=None,
        alignment_status={},
        play_timeline_pending=play_timeline_pending,
        tick=0,
        last_actions={},
        leader_input_epsilon=float(leader_input_cfg.get("change_epsilon", DEFAULT_LEADER_INPUT_EPSILON)),
        leader_input_stale_after_ticks=int(
            leader_input_cfg.get("stale_after_ticks", DEFAULT_LEADER_INPUT_STALE_TICKS)
        ),
        leader_input_last_change_tick=0,
        leader_input_status={
            "tick": 0,
            "changed": False,
            "changed_sides": [],
            "peak_abs_delta": 0.0,
            "ticks_since_change": 0,
            "last_change_tick": 0,
            "stale": False,
            "message": "Waiting for leader input.",
        },
    )
    if align_leader_on_start:
        queue_leader_alignment(
            max_step=alignment_max_step,
            max_ticks=alignment_max_ticks,
            tolerance=alignment_tolerance,
            play_after=True,
        )
    _apply_manual_y_offset(_STATE)
    _apply_manual_base_pitch_drive_targets(_STATE)

    message = f"Connected {_leader_label(cfg, side)}; driving {side} PSM control in visible Isaac Sim."
    if monitor_handoff:
        message += " Reused monitor connection."
    _set_status(
        running=True,
        tick=0,
        side=side,
        scene=str(scene_path),
        scene_id=selected_task_scene.get("id"),
        task_scene=dict(selected_task_scene),
        material_mode=material_mode,
        material_message=material_message,
        view_preset=view_preset,
        connect_calibrate=allow_calibration,
        teleop_calibrated=teleop_calibrated,
        message=message,
        last_error="",
        last_actions={},
        leader_input=dict(_STATE.get("leader_input_status", {})),
        last_limit_feedback={},
        limit_feedback_enabled=limit_feedback_enabled,
        limit_feedback_active_sides=[],
        workspace_contact_active_sides=[],
        last_workspace_contact=workspace_contact_runtime.state.to_dict(),
        leader_hold_active_sides=sorted(_STATE.get("leader_hold_active_sides", set())),
        leader_hold_targets=dict(_STATE.get("leader_hold_targets", {})),
        monitor_handoff=bool(monitor_handoff),
        motion_feedback_profile=dict(_STATE.get("motion_feedback_profile", {})),
        alignment=dict(_STATE.get("alignment_status", {})),
        gripper_closed_value=gripper_closed_value,
        manual_controls=dict(_STATE.get("manual_controls", {})),
    )
    print(message)
    print(f"Stage: {scene_path}")
    print(f"PSM material: {material_message}")
    print(f"View preset: {view_preset}")
    print(f"Limit feedback: {'enabled' if limit_feedback_enabled else 'disabled'}")
    print(f"Limit feedback max step: {limit_feedback_max_step:g}")
    print(f"Limit feedback preflight: {'required' if require_limit_preflight else 'skipped'}")
    print(f"Interactive LeRobot calibration on connect: {'enabled' if allow_calibration else 'disabled'}")
    print(f"Teleop calibration status: {teleop_calibrated}")
    print(f"Motion feedback profile: {_STATE.get('motion_feedback_profile', {})}")
    if gripper_closed_value is not None:
        print(f"Gripper closed zero: {gripper_closed_value:g}")
    return get_bridge_status()


def get_leader_action(teleop) -> dict[str, float]:
    return normalize_action(teleop.get_action())


def set_drive_target(stage, joint_path: str, value: float) -> None:
    prim = stage.GetPrimAtPath(joint_path)
    if not prim:
        raise RuntimeError(f"Missing joint prim: {joint_path}")
    attr_name = (
        "drive:linear:physics:targetPosition"
        if prim.GetTypeName() == "PhysicsPrismaticJoint"
        else "drive:angular:physics:targetPosition"
    )
    attr = prim.GetAttribute(attr_name)
    if not attr:
        raise RuntimeError(f"Missing drive target {attr_name} on {joint_path}")
    attr.Set(float(value))


def make_teleoperator(port: str, leader_id: str):
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    return SO101Leader(SO101LeaderConfig(port=port, id=leader_id, use_degrees=False))


def make_bimanual_teleoperator(cfg: dict[str, Any]):
    from lerobot.teleoperators import make_teleoperator_from_config
    from lerobot.teleoperators.bi_so_leader import BiSOLeaderConfig
    from lerobot.teleoperators.so_leader import SO101LeaderConfig

    tele_cfg = cfg["teleoperation"]
    left = tele_cfg["left_so101"]
    right = tele_cfg["right_so101"]
    return make_teleoperator_from_config(
        BiSOLeaderConfig(
            left_arm_config=SO101LeaderConfig(port=left["port"], id=left["id"], use_degrees=False),
            right_arm_config=SO101LeaderConfig(port=right["port"], id=right["id"], use_degrees=False),
        )
    )


def make_grasp_runtime(stage, cfg: dict[str, Any]) -> SutureGraspRuntime:
    grasp_cfg = cfg.get("suture_task", {}).get("runtime_grasp", {})
    return SutureGraspRuntime(
        stage,
        cfg,
        close_threshold=float(grasp_cfg.get("close_threshold", 30.0)),
        release_threshold=float(grasp_cfg.get("release_threshold", 55.0)),
        distance_threshold=float(grasp_cfg.get("distance_threshold_m", 0.08)),
    )


def make_task_runtime(stage, cfg: dict[str, Any], grasp_runtime: SutureGraspRuntime) -> SutureTaskRuntime:
    return SutureTaskRuntime(stage, cfg, grasp_runtime=grasp_runtime)


def make_training_task_runtime(stage, cfg: dict[str, Any], grasp_runtime) -> TrainingTaskRuntime:
    return TrainingTaskRuntime(stage, cfg, grasp_runtime=grasp_runtime)


def make_stitch_runtime(stage, cfg: dict[str, Any]) -> SutureStitchRuntime:
    return SutureStitchRuntime(stage, cfg)


def make_pull_through_runtime(stage, cfg: dict[str, Any]) -> SuturePullThroughRuntime:
    return SuturePullThroughRuntime(stage, cfg)


def make_contact_runtime(stage, cfg: dict[str, Any]) -> SutureContactRuntime:
    runtime = SutureContactRuntime(stage, cfg)
    runtime.start()
    return runtime


def make_workspace_contact_runtime(stage, cfg: dict[str, Any], active_sides) -> WorkspaceContactRuntime:
    runtime = WorkspaceContactRuntime(stage, cfg, active_sides)
    runtime.start()
    return runtime


def make_deformable_runtime(stage, cfg: dict[str, Any]) -> SutureDeformableRuntime:
    return SutureDeformableRuntime(stage, cfg)


def update_motion_feedback_settings(
    *,
    limit_feedback_every: int | None = None,
    limit_feedback_max_step: float | None = None,
    servo_torque_limit: float | None = None,
    servo_acceleration: float | None = None,
    alignment_max_step: float | None = None,
    alignment_max_ticks: int | None = None,
    alignment_tolerance: float | None = None,
    alignment_max_delta: float | None = None,
    alignment_block_extreme_targets: bool | None = None,
    alignment_extreme_margin: float | None = None,
    alignment_hold_after_completion: bool | None = None,
    gripper_closed_value: float | None = None,
) -> dict[str, Any]:
    if not is_bridge_running():
        raise RuntimeError("Bridge is not running.")
    state = _STATE
    if limit_feedback_every is not None:
        state["limit_feedback_every"] = max(1, int(limit_feedback_every))
    if limit_feedback_max_step is not None:
        state["limit_feedback_max_step"] = float(limit_feedback_max_step)
    profile = dict(state.get("motion_feedback_profile", {}))
    if servo_torque_limit is not None:
        profile["servo_torque_limit"] = float(servo_torque_limit)
    if servo_acceleration is not None:
        profile["servo_acceleration"] = float(servo_acceleration)
    if alignment_max_step is not None:
        profile["alignment_max_step"] = float(alignment_max_step)
    if alignment_max_ticks is not None:
        profile["alignment_max_ticks"] = int(alignment_max_ticks)
    if alignment_tolerance is not None:
        profile["alignment_tolerance"] = float(alignment_tolerance)
    if alignment_max_delta is not None:
        profile["alignment_max_delta"] = float(alignment_max_delta)
    if alignment_block_extreme_targets is not None:
        profile["alignment_block_extreme_targets"] = bool(alignment_block_extreme_targets)
    if alignment_extreme_margin is not None:
        profile["alignment_extreme_margin"] = float(alignment_extreme_margin)
    if alignment_hold_after_completion is not None:
        profile["alignment_hold_after_completion"] = bool(alignment_hold_after_completion)
    state["motion_feedback_profile"] = profile
    if gripper_closed_value is not None:
        state["gripper_closed_value"] = apply_gripper_closed_override(
            state["cfg"],
            state["side"],
            float(gripper_closed_value),
        )
    active_feedback_sides = set(state.get("limit_feedback_active_sides", set()))
    held_sides = set(state.get("leader_hold_active_sides", set()))
    profile_sides = active_feedback_sides | held_sides
    if profile_sides:
        set_teleop_servo_profile_for_sides(
            state["teleop"],
            profile_sides,
            torque_limit=profile.get("servo_torque_limit"),
            acceleration=profile.get("servo_acceleration"),
        )
        if held_sides and state.get("leader_hold_targets"):
            send_teleop_feedback(state["teleop"], dict(state["leader_hold_targets"]))
    _set_status(
        motion_feedback_profile=dict(profile),
        gripper_closed_value=state.get("gripper_closed_value"),
        leader_hold_active_sides=sorted(held_sides),
        leader_hold_targets=dict(state.get("leader_hold_targets", {})),
        message="Motion feedback settings applied.",
    )
    return get_bridge_status()


def queue_leader_alignment(
    *,
    max_step: float | None = None,
    max_ticks: int | None = None,
    tolerance: float | None = None,
    hold_after_completion: bool | None = None,
    play_after: bool = False,
) -> dict[str, Any]:
    if not is_bridge_running():
        raise RuntimeError("Bridge is not running.")
    state = _STATE
    profile = state.get("motion_feedback_profile", {})
    max_step = float(max_step if max_step is not None else profile.get("alignment_max_step", 2.0))
    max_ticks = int(max_ticks if max_ticks is not None else profile.get("alignment_max_ticks", 120))
    tolerance = float(tolerance if tolerance is not None else profile.get("alignment_tolerance", 1.0))
    max_delta = float(profile.get("alignment_max_delta", 18.0))
    block_extreme_targets = bool(profile.get("alignment_block_extreme_targets", True))
    extreme_margin = float(profile.get("alignment_extreme_margin", 5.0))
    hold_after_completion = (
        bool(profile.get("alignment_hold_after_completion", True))
        if hold_after_completion is None
        else bool(hold_after_completion)
    )
    active_sides = tuple(state.get("active_sides") or active_sides_for(state["side"]))
    current_actions = _read_actions(state)
    targets = {
        side: so101_action_from_psm_drive_targets(state["stage"], state["cfg"]["arms"][side])
        for side in active_sides
    }
    guard_reasons = alignment_guard_reasons(
        current_actions,
        targets,
        max_delta=max_delta,
        block_extreme_targets=block_extreme_targets,
        extreme_margin=extreme_margin,
    )
    if guard_reasons:
        set_teleop_torque_for_sides(state["teleop"], set(active_sides), False)
        state["alignment"] = None
        state["alignment_status"] = {
            "active": False,
            "refused": True,
            "sides": list(active_sides),
            "current": current_actions,
            "targets": targets,
            "reasons": guard_reasons,
        }
        _set_status(
            alignment=dict(state["alignment_status"]),
            message="Leader alignment refused by safety guard.",
        )
        return get_bridge_status()
    state["alignment"] = {
        "active": True,
        "tick": 0,
        "max_ticks": max(1, max_ticks),
        "max_step": max_step,
        "tolerance": tolerance,
        "sides": active_sides,
        "targets": targets,
        "hold_after_completion": hold_after_completion,
        "play_after": bool(play_after),
    }
    state["alignment_status"] = {
        "active": True,
        "tick": 0,
        "max_ticks": max(1, max_ticks),
        "sides": list(active_sides),
        "targets": targets,
        "hold_after_completion": hold_after_completion,
    }
    if state.get("limit_feedback_active_sides"):
        set_teleop_torque_for_sides(state["teleop"], set(state["limit_feedback_active_sides"]), False)
        state["limit_feedback_active_sides"] = set()
    if state.get("leader_hold_active_sides"):
        state["leader_hold_active_sides"] = set()
        state["leader_hold_targets"] = {}
    set_teleop_servo_profile_for_sides(
        state["teleop"],
        set(active_sides),
        torque_limit=profile.get("servo_torque_limit"),
        acceleration=profile.get("servo_acceleration"),
    )
    set_teleop_torque_for_sides(state["teleop"], set(active_sides), True)
    _set_status(alignment=dict(state["alignment_status"]), message="Leader alignment queued.")
    return get_bridge_status()


def cancel_leader_alignment(reason: str = "Leader alignment cancelled.") -> dict[str, Any]:
    if not is_bridge_running():
        raise RuntimeError("Bridge is not running.")
    state = _STATE
    alignment = state.get("alignment") or {}
    active_sides = tuple(alignment.get("sides") or state.get("active_sides") or active_sides_for(state["side"]))
    set_teleop_torque_for_sides(state["teleop"], set(active_sides), False)
    state["alignment"] = None
    state["alignment_status"] = {
        "active": False,
        "cancelled": True,
        "sides": list(active_sides),
    }
    if state.pop("play_timeline_pending", False):
        state["timeline"].stop()
    _set_status(alignment=dict(state["alignment_status"]), message=reason)
    return get_bridge_status()


def hold_leader_current_pose() -> dict[str, Any]:
    """Enable low-stiffness leader torque at the current measured pose."""
    if not is_bridge_running():
        raise RuntimeError("Bridge is not running.")
    state = _STATE
    active_sides = tuple(state.get("active_sides") or active_sides_for(state["side"]))
    actions = _read_actions(state)
    command = _hold_feedback_command(state, actions, active_sides)
    if not command:
        _set_status(
            leader_hold_active_sides=sorted(state.get("leader_hold_active_sides", set())),
            message="Leader hold refused: no readable leader pose.",
        )
        return get_bridge_status()
    profile = state.get("motion_feedback_profile", {})
    set_teleop_servo_profile_for_sides(
        state["teleop"],
        set(active_sides),
        torque_limit=profile.get("servo_torque_limit"),
        acceleration=profile.get("servo_acceleration"),
    )
    send_teleop_feedback(state["teleop"], command)
    set_teleop_torque_for_sides(state["teleop"], set(active_sides), True)
    state["leader_hold_active_sides"] = set(active_sides)
    state["leader_hold_targets"] = dict(command)
    _set_status(
        leader_hold_active_sides=sorted(state["leader_hold_active_sides"]),
        leader_hold_targets=dict(state["leader_hold_targets"]),
        message="Leader hold enabled at current pose.",
    )
    return get_bridge_status()


def release_leader_servos(reason: str = "Leader servos released.") -> dict[str, Any]:
    if not is_bridge_running():
        raise RuntimeError("Bridge is not running.")
    state = _STATE
    alignment = state.get("alignment") or {}
    active_sides = (
        set(state.get("leader_hold_active_sides", set()))
        | set(state.get("limit_feedback_active_sides", set()))
        | set(alignment.get("sides") or ())
        | set(state.get("active_sides") or active_sides_for(state["side"]))
    )
    set_teleop_torque_for_sides(state["teleop"], active_sides, False)
    state["alignment"] = None
    state["alignment_status"] = {
        "active": False,
        "released": True,
        "sides": sorted(active_sides),
    }
    state["limit_feedback_active_sides"] = set()
    state["leader_hold_active_sides"] = set()
    state["leader_hold_targets"] = {}
    _set_status(
        alignment=dict(state["alignment_status"]),
        limit_feedback_active_sides=[],
        leader_hold_active_sides=[],
        leader_hold_targets={},
        message=reason,
    )
    return get_bridge_status()


def align_leader_to_stage_pose(
    *,
    max_step: float | None = None,
    max_ticks: int | None = None,
    tolerance: float | None = None,
    hold_after_completion: bool | None = None,
) -> dict[str, Any]:
    return queue_leader_alignment(
        max_step=max_step,
        max_ticks=max_ticks,
        tolerance=tolerance,
        hold_after_completion=hold_after_completion,
        play_after=False,
    )


def _read_actions(state: dict[str, Any]) -> dict[str, dict[str, float]]:
    raw_action = state["teleop"].get_action()
    state["last_raw_action_keys"] = _raw_action_keys(raw_action)
    if state["side"] == "both":
        actions = split_raw_action(raw_action)
    else:
        actions = {state["side"]: normalize_action(raw_action)}
    active_sides = tuple(state.get("active_sides") or active_sides_for(state["side"]))
    state["last_empty_action_sides"] = [side for side in active_sides if not actions.get(side)]
    return actions


def _raw_action_keys(raw_action: Any) -> list[str]:
    if not isinstance(raw_action, dict):
        return []
    keys: list[str] = []
    for key, value in raw_action.items():
        keys.append(str(key))
        if isinstance(value, dict):
            keys.extend(f"{key}.{nested_key}" for nested_key in value)
    return sorted(keys)


def _read_monitor_actions(state: dict[str, Any]) -> dict[str, dict[str, float]]:
    raw_action = state["teleop"].get_action()
    state["last_raw_action_keys"] = _raw_action_keys(raw_action)
    if state["side"] == "both":
        actions = split_raw_action(raw_action)
    else:
        actions = {state["side"]: normalize_action(raw_action)}
    active_sides = tuple(state.get("active_sides") or active_sides_for(state["side"]))
    state["last_empty_action_sides"] = [side for side in active_sides if not actions.get(side)]
    return actions


def _monitor_message(state: dict[str, Any], default: str) -> str:
    empty_sides = state.get("last_empty_action_sides", [])
    if empty_sides:
        return f"Leader monitor has no normalized SO-101 axes for {', '.join(empty_sides)}."
    return default


def _monitor_deltas(
    actions: dict[str, dict[str, float]],
    baseline: dict[str, dict[str, float]],
) -> dict[str, dict[str, float]]:
    deltas: dict[str, dict[str, float]] = {}
    for side, action in actions.items():
        base = baseline.get(side, {})
        deltas[side] = {
            key: round(float(value) - float(base.get(key, value)), 4)
            for key, value in action.items()
        }
    return deltas


def _peak_abs_delta(deltas: dict[str, dict[str, float]]) -> float:
    peak = 0.0
    for side_deltas in deltas.values():
        for value in side_deltas.values():
            peak = max(peak, abs(float(value)))
    return round(peak, 4)


def _action_delta(
    previous: dict[str, dict[str, float]],
    current: dict[str, dict[str, float]],
) -> dict[str, dict[str, float]]:
    deltas: dict[str, dict[str, float]] = {}
    for side in sorted(set(previous) | set(current)):
        previous_side = previous.get(side, {})
        current_side = current.get(side, {})
        keys = sorted(set(previous_side) | set(current_side))
        side_delta: dict[str, float] = {}
        for key in keys:
            if key not in current_side:
                side_delta[key] = round(-float(previous_side.get(key, 0.0)), 4)
            elif key not in previous_side:
                side_delta[key] = round(float(current_side.get(key, 0.0)), 4)
            else:
                side_delta[key] = round(float(current_side[key]) - float(previous_side[key]), 4)
        if side_delta:
            deltas[side] = side_delta
    return deltas


def _update_leader_input_status(
    state: dict[str, Any],
    actions: dict[str, dict[str, float]],
) -> dict[str, Any]:
    tick = int(state.get("tick", 0))
    previous = state.get("last_actions", {})
    epsilon = float(state.get("leader_input_epsilon", DEFAULT_LEADER_INPUT_EPSILON))
    stale_after_ticks = max(1, int(state.get("leader_input_stale_after_ticks", DEFAULT_LEADER_INPUT_STALE_TICKS)))
    empty_action_sides = list(state.get("last_empty_action_sides", []))
    raw_action_keys = list(state.get("last_raw_action_keys", []))

    if empty_action_sides:
        status = {
            "tick": tick,
            "changed": False,
            "changed_sides": [],
            "peak_abs_delta": 0.0,
            "ticks_since_change": 0,
            "last_change_tick": int(state.get("leader_input_last_change_tick", tick)),
            "stale": True,
            "empty_action_sides": empty_action_sides,
            "raw_action_keys": raw_action_keys,
            "message": f"Leader read has no normalized SO-101 axes for {', '.join(empty_action_sides)}.",
        }
        state["last_actions"] = actions
        state["leader_input_status"] = status
        return status

    if not previous:
        last_change_tick = tick
        state["leader_input_last_change_tick"] = last_change_tick
        status = {
            "tick": tick,
            "changed": False,
            "changed_sides": [],
            "peak_abs_delta": 0.0,
            "ticks_since_change": 0,
            "last_change_tick": last_change_tick,
            "stale": False,
            "empty_action_sides": [],
            "raw_action_keys": raw_action_keys,
            "message": "Leader input baseline captured.",
        }
    else:
        deltas = _action_delta(previous, actions)
        changed_sides = sorted(
            side
            for side, side_deltas in deltas.items()
            if any(abs(float(value)) > epsilon for value in side_deltas.values())
        )
        peak = _peak_abs_delta(deltas)
        if changed_sides:
            last_change_tick = tick
            state["leader_input_last_change_tick"] = tick
        else:
            last_change_tick = int(state.get("leader_input_last_change_tick", tick))
        ticks_since_change = max(0, tick - last_change_tick)
        stale = ticks_since_change >= stale_after_ticks
        if changed_sides:
            message = f"Leader input moving: peak delta {peak:g}."
        elif stale:
            message = f"Leader input unchanged for {ticks_since_change} ticks."
        else:
            message = f"Leader input steady for {ticks_since_change} ticks."
        status = {
            "tick": tick,
            "changed": bool(changed_sides),
            "changed_sides": changed_sides,
            "peak_abs_delta": peak,
            "ticks_since_change": ticks_since_change,
            "last_change_tick": last_change_tick,
            "stale": stale,
            "empty_action_sides": [],
            "raw_action_keys": raw_action_keys,
            "message": message,
        }

    state["last_actions"] = actions
    state["leader_input_status"] = status
    return status


def _poll_leader_monitor() -> None:
    state = _MONITOR_STATE
    state["tick"] = int(state.get("tick", 0)) + 1
    previous_actions = state.get("last_actions", {})
    actions = _read_monitor_actions(state)
    baseline = state.get("baseline", {})
    deltas = _monitor_deltas(actions, baseline)
    sample_deltas = _action_delta(previous_actions, actions) if previous_actions else {}
    peak = _peak_abs_delta(deltas)
    sample_peak = _peak_abs_delta(sample_deltas)
    epsilon = float(state.get("motion_epsilon", DEFAULT_LEADER_INPUT_EPSILON))
    moving = peak > epsilon or sample_peak > epsilon
    state["last_actions"] = actions
    state["last_deltas"] = deltas
    state["last_sample_deltas"] = sample_deltas
    _set_monitor_status(
        running=True,
        tick=state["tick"],
        side=state.get("side"),
        active_sides=list(state.get("active_sides", ())),
        last_actions=actions,
        raw_action_keys=list(state.get("last_raw_action_keys", [])),
        empty_action_sides=list(state.get("last_empty_action_sides", [])),
        baseline=baseline,
        deltas=deltas,
        peak_abs_delta=peak,
        sample_deltas=sample_deltas,
        sample_peak_abs_delta=sample_peak,
        moving=moving,
        motion_epsilon=epsilon,
        monitor_hold_active_sides=sorted(state.get("monitor_hold_active_sides", set())),
        monitor_hold_targets=dict(state.get("monitor_hold_targets", {})),
        message=_monitor_message(state, f"Leader monitor {'moving' if moving else 'steady'} at tick {state['tick']}."),
    )


def _on_monitor_update(_event) -> None:
    try:
        if is_leader_monitor_running():
            _poll_leader_monitor()
    except Exception as exc:
        print(f"SO-101 leader monitor error: {exc}")
        stop_leader_monitor(reason=f"Leader monitor stopped after error: {exc}")


def _hold_feedback_command(
    state: dict[str, Any],
    actions: dict[str, dict[str, float]],
    active_sides: tuple[str, ...] | set[str],
) -> dict[str, float]:
    command: dict[str, float] = {}
    for side in active_sides:
        feedback = feedback_from_so101_action(actions.get(side, {}))
        if state["side"] == "both":
            command.update(feedback_for_side(feedback, side))
        else:
            command.update(feedback)
    return command


def _refresh_leader_hold_after_feedback(state: dict[str, Any], actions: dict[str, dict[str, float]]) -> None:
    held_sides = set(state.get("leader_hold_active_sides", set()))
    if not held_sides:
        return
    profile = state.get("motion_feedback_profile", {})
    set_teleop_servo_profile_for_sides(
        state["teleop"],
        held_sides,
        torque_limit=profile.get("servo_torque_limit"),
        acceleration=profile.get("servo_acceleration"),
    )
    command = _hold_feedback_command(state, actions, held_sides)
    if command:
        send_teleop_feedback(state["teleop"], command)
        state["leader_hold_targets"] = dict(command)
    set_teleop_torque_for_sides(state["teleop"], held_sides, True)


def _release_leader_hold_on_motion(
    state: dict[str, Any],
    leader_input: dict[str, Any],
    actions: dict[str, dict[str, float]],
) -> list[str]:
    """Drop soft-hold torque once the operator starts moving a held leader."""
    held_sides = set(state.get("leader_hold_active_sides", set()))
    if not held_sides or not leader_input.get("changed"):
        return []
    if state.get("motion_feedback_profile", {}).get("release_hold_on_operator_motion", True) is False:
        return []
    changed_sides = set(leader_input.get("changed_sides") or [])
    active_limit_sides = set(state.get("limit_feedback_active_sides", set()))
    release_sides = held_sides & changed_sides - active_limit_sides
    if not release_sides:
        return []

    set_teleop_torque_for_sides(state["teleop"], release_sides, False)
    remaining_sides = held_sides - release_sides
    state["leader_hold_active_sides"] = remaining_sides
    if remaining_sides:
        _refresh_leader_hold_after_feedback(state, actions)
    else:
        state["leader_hold_targets"] = {}
    return sorted(release_sides)


def update_manual_dof_settings(
    *,
    tool_yaw_deg: float | None = None,
    base_pitch_deg: float | None = None,
    y_offset_m: float | None = None,
    left_tool_yaw_deg: float | None = None,
    left_base_pitch_deg: float | None = None,
    left_y_offset_m: float | None = None,
    right_tool_yaw_deg: float | None = None,
    right_base_pitch_deg: float | None = None,
    right_y_offset_m: float | None = None,
) -> dict[str, Any]:
    if not is_bridge_running():
        raise RuntimeError("Bridge is not running.")
    state = _STATE
    controls = _normalized_manual_controls(state.get("manual_controls", {}))
    _set_manual_control_value_for_all(controls, "tool_yaw_deg", tool_yaw_deg)
    _set_manual_control_value_for_all(controls, "base_pitch_deg", base_pitch_deg)
    _set_manual_control_value_for_all(controls, "y_offset_m", y_offset_m)
    _set_manual_control_value(controls, "left", "tool_yaw_deg", left_tool_yaw_deg)
    _set_manual_control_value(controls, "left", "base_pitch_deg", left_base_pitch_deg)
    _set_manual_control_value(controls, "left", "y_offset_m", left_y_offset_m)
    _set_manual_control_value(controls, "right", "tool_yaw_deg", right_tool_yaw_deg)
    _set_manual_control_value(controls, "right", "base_pitch_deg", right_base_pitch_deg)
    _set_manual_control_value(controls, "right", "y_offset_m", right_y_offset_m)
    state["manual_controls"] = controls
    _apply_manual_y_offset(state)
    _apply_manual_base_pitch_drive_targets(state)
    _apply_manual_tool_yaw_drive_targets(state)
    _set_status(
        manual_controls=dict(controls),
        message="Manual DOF controls applied.",
    )
    return get_bridge_status()


def apply_manual_controls_to_stage(
    stage,
    cfg: dict[str, Any],
    active_sides: tuple[str, ...] | set[str],
    *,
    tool_yaw_deg: float = 0.0,
    base_pitch_deg: float = 0.0,
    y_offset_m: float = 0.0,
    left_tool_yaw_deg: float | None = None,
    left_base_pitch_deg: float | None = None,
    left_y_offset_m: float | None = None,
    right_tool_yaw_deg: float | None = None,
    right_base_pitch_deg: float | None = None,
    right_y_offset_m: float | None = None,
    manual_y_base_translates: dict[str, tuple[float, float, float]] | None = None,
) -> dict[str, Any]:
    manual_controls = _normalized_manual_controls(
        {"tool_yaw_deg": float(tool_yaw_deg), "base_pitch_deg": float(base_pitch_deg), "y_offset_m": float(y_offset_m)}
    )
    _set_manual_control_value(manual_controls, "left", "tool_yaw_deg", left_tool_yaw_deg)
    _set_manual_control_value(manual_controls, "left", "base_pitch_deg", left_base_pitch_deg)
    _set_manual_control_value(manual_controls, "left", "y_offset_m", left_y_offset_m)
    _set_manual_control_value(manual_controls, "right", "tool_yaw_deg", right_tool_yaw_deg)
    _set_manual_control_value(manual_controls, "right", "base_pitch_deg", right_base_pitch_deg)
    _set_manual_control_value(manual_controls, "right", "y_offset_m", right_y_offset_m)
    state = {
        "stage": stage,
        "cfg": cfg,
        "active_sides": tuple(active_sides),
        "manual_controls": manual_controls,
        "manual_y_base_translates": manual_y_base_translates if manual_y_base_translates is not None else {},
    }
    _apply_manual_y_offset(state)
    _apply_manual_base_pitch_drive_targets(state)
    _apply_manual_tool_yaw_drive_targets(state)
    return dict(state["manual_controls"])


def _manual_controlled_targets(
    state: dict[str, Any],
    side: str,
    targets: dict[str, float],
) -> dict[str, float]:
    adjusted = dict(targets)
    if not state.get("manual_controls"):
        return adjusted
    controls = _manual_controls_for_side(state, side)

    pitch_path = state.get("cfg", {}).get("arms", {}).get(side, {}).get("joint_paths", {}).get("pitch")
    if pitch_path and pitch_path in adjusted:
        pitch_offset = float(controls.get("base_pitch_deg", 0.0))
        pitch_target, _reason = clamp_to_joint_limits(
            state.get("stage"),
            pitch_path,
            float(adjusted[pitch_path]) + pitch_offset,
        )
        adjusted[pitch_path] = pitch_target

    if "tool_yaw_deg" in controls:
        joint_path = state.get("cfg", {}).get("arms", {}).get(side, {}).get("joint_paths", {}).get("tool_yaw")
        if joint_path:
            target, _reason = clamp_to_joint_limits(
                state.get("stage"),
                joint_path,
                float(controls.get("tool_yaw_deg", 0.0)),
            )
            adjusted[joint_path] = target
    return adjusted


def _apply_manual_y_offset(state: dict[str, Any]) -> None:
    stage = state.get("stage")
    cfg = state.get("cfg", {})
    if stage is None:
        return
    bases = state.setdefault("manual_y_base_translates", {})
    for side in tuple(state.get("active_sides") or active_sides_for(state.get("side", "left"))):
        root_path = _robot_xform_root_path(stage, cfg, side)
        if not root_path:
            continue
        prim = stage.GetPrimAtPath(root_path)
        if not prim:
            continue
        translate_op, current = _translate_op_and_value(prim)
        if root_path not in bases:
            bases[root_path] = current
        base = bases[root_path]
        y_offset_m = _manual_controls_for_side(state, side).get("y_offset_m", 0.0)
        translate_op.Set((float(base[0]), float(base[1]) + float(y_offset_m), float(base[2])))
    _retarget_robot_fixed_joint_frames(stage, cfg, tuple(state.get("active_sides") or ()))


def _apply_manual_tool_yaw_drive_targets(state: dict[str, Any], tool_yaw_deg: float | None = None) -> None:
    stage = state.get("stage")
    cfg = state.get("cfg", {})
    if stage is None:
        return
    for side in tuple(state.get("active_sides") or active_sides_for(state.get("side", "left"))):
        joint_path = cfg.get("arms", {}).get(side, {}).get("joint_paths", {}).get("tool_yaw")
        if not joint_path:
            continue
        side_tool_yaw_deg = _manual_controls_for_side(state, side).get("tool_yaw_deg", 0.0) if tool_yaw_deg is None else tool_yaw_deg
        target, _reason = clamp_to_joint_limits(stage, joint_path, float(side_tool_yaw_deg))
        _try_set_drive_target(stage, joint_path, target)


def _apply_manual_base_pitch_drive_targets(state: dict[str, Any], base_pitch_deg: float | None = None) -> None:
    stage = state.get("stage")
    cfg = state.get("cfg", {})
    if stage is None:
        return
    for side in tuple(state.get("active_sides") or active_sides_for(state.get("side", "left"))):
        joint_path = cfg.get("arms", {}).get(side, {}).get("joint_paths", {}).get("pitch")
        if not joint_path:
            continue
        side_base_pitch_deg = (
            _manual_controls_for_side(state, side).get("base_pitch_deg", 0.0)
            if base_pitch_deg is None
            else base_pitch_deg
        )
        target, _reason = clamp_to_joint_limits(stage, joint_path, float(side_base_pitch_deg))
        _try_set_drive_target(stage, joint_path, target)


def _robot_xform_root_path(stage, cfg: dict[str, Any], side: str) -> str | None:
    robot_prim = str(cfg.get("scene", {}).get("robots", {}).get(side, {}).get("prim", ""))
    if not robot_prim:
        return None
    parent_path = "/".join(robot_prim.rstrip("/").split("/")[:-1])
    if parent_path and stage.GetPrimAtPath(parent_path):
        return parent_path
    return robot_prim if stage.GetPrimAtPath(robot_prim) else None


def _translate_op_and_value(prim) -> tuple[Any, tuple[float, float, float]]:
    from pxr import UsdGeom

    xformable = UsdGeom.Xformable(prim)
    translate_op = None
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
            break
    if translate_op is None:
        translate_op = xformable.AddTranslateOp()
        current = (0.0, 0.0, 0.0)
    else:
        value = translate_op.Get() or (0.0, 0.0, 0.0)
        current = (float(value[0]), float(value[1]), float(value[2]))
    return translate_op, current


def _retarget_robot_fixed_joint_frames(stage, cfg: dict[str, Any], active_sides: tuple[str, ...]) -> None:
    from pxr import Gf, Sdf, Usd, UsdGeom

    for side in active_sides:
        arm_cfg = cfg.get("arms", {}).get(side, {})
        robot_prim = cfg.get("scene", {}).get("robots", {}).get(side, {}).get("prim")
        prefix = arm_cfg.get("psm_prefix")
        if not robot_prim or not prefix:
            continue
        body_path = f"{robot_prim}/{prefix}_base"
        joint_path = f"{body_path}/FixedJoint"
        body = stage.GetPrimAtPath(body_path)
        joint = stage.GetPrimAtPath(joint_path)
        if not body or not joint:
            continue
        body_world = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        pos = body_world.ExtractTranslation()
        quat = body_world.ExtractRotationQuat()
        joint.CreateAttribute("physics:localPos0", Sdf.ValueTypeNames.Point3f).Set(
            Gf.Vec3f(float(pos[0]), float(pos[1]), float(pos[2]))
        )
        joint.CreateAttribute("physics:localRot0", Sdf.ValueTypeNames.Quatf).Set(
            Gf.Quatf(float(quat.GetReal()), Gf.Vec3f(*(float(v) for v in quat.GetImaginary())))
        )
        joint.CreateAttribute("physics:localPos1", Sdf.ValueTypeNames.Point3f).Set(Gf.Vec3f(0.0, 0.0, 0.0))
        joint.CreateAttribute("physics:localRot1", Sdf.ValueTypeNames.Quatf).Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))


def _try_set_drive_target(stage, joint_path: str, value: float) -> None:
    prim = stage.GetPrimAtPath(joint_path)
    if not prim:
        return
    attr_name = (
        "drive:linear:physics:targetPosition"
        if prim.GetTypeName() == "PhysicsPrismaticJoint"
        else "drive:angular:physics:targetPosition"
    )
    attr = prim.GetAttribute(attr_name)
    if attr:
        attr.Set(float(value))


def _workspace_guarded_targets(
    state: dict[str, Any],
    side: str,
    targets: dict[str, float],
) -> dict[str, float]:
    last_safe = state.setdefault("last_safe_targets_by_side", {})
    if side in set(state.get("workspace_contact_active_sides", set())):
        safe_targets = last_safe.get(side)
        if safe_targets:
            return dict(safe_targets)
        return dict(targets)
    last_safe[side] = dict(targets)
    return dict(targets)


def _workspace_contact_feedback_command(
    state: dict[str, Any],
    actions: dict[str, dict[str, float]],
    contact_sides: set[str],
) -> dict[str, float]:
    feedback_cfg = state.get("cfg", {}).get("teleoperation", {}).get("workspace_contact_feedback", {})
    if not feedback_cfg.get("enabled", True):
        return {}
    axis = str(feedback_cfg.get("recoil_axis", "elbow_flex")).removesuffix(".pos")
    step = abs(float(feedback_cfg.get("recoil_step", 8.0)))
    lower = float(feedback_cfg.get("recoil_min", -100.0))
    upper = float(feedback_cfg.get("recoil_max", 100.0))
    command: dict[str, float] = {}
    for side in sorted(contact_sides):
        current = actions.get(side, {}).get(axis)
        if current is None:
            continue
        target = max(lower, min(upper, float(current) - step))
        feedback = {f"{axis}.pos": target}
        if state.get("side") == "both":
            command.update(feedback_for_side(feedback, side))
        else:
            command.update(feedback)
    return command


def _update_alignment(state: dict[str, Any], actions: dict[str, dict[str, float]]) -> bool:
    alignment = state.get("alignment")
    if not alignment or not alignment.get("active"):
        return False

    alignment["tick"] += 1
    active_sides = tuple(alignment.get("sides") or state.get("active_sides") or active_sides_for(state["side"]))
    max_step = float(alignment.get("max_step", 2.0))
    tolerance = float(alignment.get("tolerance", 1.0))
    done = True
    command: dict[str, float] = {}
    for side in active_sides:
        target_action = dict(alignment.get("targets", {}).get(side, {}))
        current_action = actions.get(side, {})
        if target_action and not _action_within_tolerance(current_action, target_action, tolerance):
            done = False
        side_feedback = rate_limit_feedback(feedback_from_so101_action(target_action), current_action, max_step)
        if state["side"] == "both":
            command.update(feedback_for_side(side_feedback, side))
        else:
            command.update(side_feedback)

    expired = alignment["tick"] >= int(alignment.get("max_ticks", 1))
    if command and not done and not expired:
        send_teleop_feedback(state["teleop"], command)

    if done or expired:
        alignment["active"] = False
        hold_after_completion = bool(
            alignment.get(
                "hold_after_completion",
                state.get("motion_feedback_profile", {}).get("alignment_hold_after_completion", True),
            )
        )
        hold_command = {}
        if hold_after_completion:
            profile = state.get("motion_feedback_profile", {})
            hold_command = _hold_feedback_command(state, actions, active_sides)
            if hold_command:
                set_teleop_servo_profile_for_sides(
                    state["teleop"],
                    set(active_sides),
                    torque_limit=profile.get("servo_torque_limit"),
                    acceleration=profile.get("servo_acceleration"),
                )
                send_teleop_feedback(state["teleop"], hold_command)
                set_teleop_torque_for_sides(state["teleop"], set(active_sides), True)
                state["leader_hold_active_sides"] = set(active_sides)
                state["leader_hold_targets"] = dict(hold_command)
        if not hold_command:
            set_teleop_torque_for_sides(state["teleop"], set(active_sides), False)
            state["leader_hold_active_sides"] = set()
            state["leader_hold_targets"] = {}
        state["alignment_status"] = {
            "active": False,
            "done": bool(done),
            "expired": bool(expired and not done),
            "tick": alignment["tick"],
            "sides": list(active_sides),
            "targets": alignment.get("targets", {}),
            "hold_after_completion": hold_after_completion,
            "hold_active": bool(hold_command),
        }
        play_after = bool(alignment.get("play_after"))
        play_timeline_pending = bool(state.pop("play_timeline_pending", False))
        if play_after or play_timeline_pending:
            state["timeline"].play()
        message = "Leader alignment complete." if done else "Leader alignment stopped at max ticks."
        if hold_command:
            message += " Soft hold active."
        _set_status(
            alignment=dict(state["alignment_status"]),
            leader_hold_active_sides=sorted(state.get("leader_hold_active_sides", set())),
            leader_hold_targets=dict(state.get("leader_hold_targets", {})),
            message=message,
        )
        return True

    state["alignment_status"] = {
        "active": True,
        "tick": alignment["tick"],
        "max_ticks": alignment.get("max_ticks"),
        "sides": list(active_sides),
        "command": command,
        "targets": alignment.get("targets", {}),
        "hold_after_completion": bool(alignment.get("hold_after_completion", False)),
    }
    _set_status(alignment=dict(state["alignment_status"]), message=f"Leader alignment tick {alignment['tick']}.")
    return True


def _action_within_tolerance(
    current_action: dict[str, float],
    target_action: dict[str, float],
    tolerance: float,
) -> bool:
    if not target_action:
        return True
    for key, target in target_action.items():
        current = current_action.get(key)
        if current is None or abs(float(current) - float(target)) > tolerance:
            return False
    return True


def on_update(_event) -> None:
    state = _STATE
    state["tick"] += 1
    try:
        actions = _read_actions(state)
        leader_input = _update_leader_input_status(state, actions)
        active_sides = tuple(state.get("active_sides") or active_sides_for(state["side"]))
        workspace_contact_state = state["workspace_contact_runtime"].update()
        workspace_contact_sides = set(workspace_contact_state.active_sides)
        state["workspace_contact_active_sides"] = set(workspace_contact_sides)

        if _update_alignment(state, actions):
            _set_status(
                running=True,
                tick=state["tick"],
                side=state["side"],
                last_actions=actions,
                leader_input=leader_input,
                limit_feedback_active_sides=sorted(state.get("limit_feedback_active_sides", set())),
                workspace_contact_active_sides=sorted(state.get("workspace_contact_active_sides", set())),
                last_workspace_contact=workspace_contact_state.to_dict(),
                leader_hold_active_sides=sorted(state.get("leader_hold_active_sides", set())),
            )
            return

        released_hold_sides = _release_leader_hold_on_motion(state, leader_input, actions)
        if released_hold_sides:
            leader_input = dict(leader_input)
            leader_input["released_hold_sides"] = released_hold_sides
            state["leader_input_status"] = leader_input

        all_targets = {}
        limit_feedback = {}
        limit_feedback_target = {}
        limit_debug = {}
        for side in active_sides:
            mapping = bidirectional_targets_from_so101(actions[side], state["cfg"]["arms"][side], state["stage"])
            targets = _manual_controlled_targets(state, side, mapping.targets)
            targets = _workspace_guarded_targets(state, side, targets)
            for joint_path, value in targets.items():
                if math.isfinite(value):
                    set_drive_target(state["stage"], joint_path, value)
            all_targets.update(targets)
            if mapping.feedback:
                feedback_command = rate_limit_feedback(
                    mapping.feedback,
                    actions[side],
                    state["limit_feedback_max_step"],
                )
                if state["side"] == "both":
                    limit_feedback_target.update(feedback_for_side(mapping.feedback, side))
                    limit_feedback.update(feedback_for_side(feedback_command, side))
                else:
                    limit_feedback_target.update(mapping.feedback)
                    limit_feedback.update(feedback_command)
                limit_debug[side] = mapping.limit_reasons

        workspace_feedback = _workspace_contact_feedback_command(state, actions, workspace_contact_sides)
        if workspace_feedback:
            limit_feedback.update(workspace_feedback)
            limit_feedback_target.update(workspace_feedback)
            for side in workspace_contact_sides:
                limit_debug.setdefault(side, {})["workspace_contact"] = "solid_workspace_contact"

        if (state["limit_feedback_enabled"] or workspace_feedback) and limit_feedback:
            torque_sides = feedback_sides(limit_feedback) or set(active_sides)
            previous_torque_sides = state["limit_feedback_active_sides"]
            held_sides = set(state.get("leader_hold_active_sides", set()))
            released_sides = previous_torque_sides - torque_sides
            for side in released_sides - held_sides:
                set_teleop_torque_for_sides(state["teleop"], {side}, False)
            if released_sides & held_sides:
                _refresh_leader_hold_after_feedback(state, actions)
            for side in torque_sides - previous_torque_sides:
                profile = state.get("motion_feedback_profile", {})
                set_teleop_servo_profile_for_sides(
                    state["teleop"],
                    {side},
                    torque_limit=profile.get("servo_torque_limit"),
                    acceleration=profile.get("servo_acceleration"),
                )
                set_teleop_torque_for_sides(state["teleop"], {side}, True)
            state["limit_feedback_active_sides"] = torque_sides
            if torque_sides - previous_torque_sides or state["tick"] % state["limit_feedback_every"] == 0:
                send_teleop_feedback(state["teleop"], limit_feedback)
        elif state["limit_feedback_active_sides"]:
            held_sides = set(state.get("leader_hold_active_sides", set()))
            release_sides = set(state["limit_feedback_active_sides"]) - held_sides
            if release_sides:
                set_teleop_torque_for_sides(state["teleop"], release_sides, False)
            if held_sides:
                _refresh_leader_hold_after_feedback(state, actions)
            state["limit_feedback_active_sides"] = set()

        state["grasp_runtime"].update(actions)
        task_state = state["task_runtime"].update()
        deformable_state = state["deformable_runtime"].update()
        stitch_state = state["stitch_runtime"].update(task_state, deformable_state)
        pull_through_state = state["pull_through_runtime"].update(task_state, stitch_state)
        contact_state = state["contact_runtime"].update()
        _set_status(
            running=True,
            tick=state["tick"],
            side=state["side"],
            last_actions=actions,
            leader_input=leader_input,
            last_targets=all_targets,
            last_limit_feedback=limit_feedback,
            last_limit_feedback_target=limit_feedback_target,
            last_limit_debug=limit_debug,
            workspace_contact_active_sides=sorted(workspace_contact_sides),
            leader_hold_active_sides=sorted(state.get("leader_hold_active_sides", set())),
            leader_hold_targets=dict(state.get("leader_hold_targets", {})),
            last_task=task_state.to_dict(),
            last_stitch=stitch_state.to_dict(),
            last_pull_through=pull_through_state.to_dict(),
            last_deformable=deformable_state.to_dict(),
            last_contact=contact_state.to_dict(),
            last_workspace_contact=workspace_contact_state.to_dict(),
            motion_feedback_profile=dict(state.get("motion_feedback_profile", {})),
            gripper_closed_value=state.get("gripper_closed_value"),
            manual_controls=dict(state.get("manual_controls", {})),
            alignment=dict(state.get("alignment_status", {})),
            message=f"Bridge running: {state['side']} tick {state['tick']}",
        )
        if state["tick"] % state["print_every"] == 0:
            print(
                json.dumps(
                    {
                        "actions": actions,
                        "leader_input": leader_input,
                        "targets": all_targets,
                        "limit_feedback": limit_feedback,
                        "limit_feedback_target": limit_feedback_target,
                        "limit_debug": limit_debug,
                        "task": task_state.to_dict(),
                        "stitch": stitch_state.to_dict(),
                        "pull_through": pull_through_state.to_dict(),
                        "deformable": deformable_state.to_dict(),
                        "contact": contact_state.to_dict(),
                        "workspace_contact": workspace_contact_state.to_dict(),
                        "manual_controls": state.get("manual_controls", {}),
                    },
                    sort_keys=True,
                )
            )
    except Exception as exc:
        print(f"SO-101 dVRK bridge error: {exc}")
        _set_status(last_error=str(exc))
        stop_bridge(reason=f"Bridge stopped after error: {exc}")


def main() -> None:
    start_bridge(
        side=os.environ.get("SO101_DVRK_SIDE", "left"),
        config_path=os.environ.get("SO101_DVRK_CONFIG", str(ROOT / "configs" / "so101_dvrk_mapping.yaml")),
        scene_id=os.environ.get("SO101_DVRK_SCENE_ID"),
        use_env_overrides=True,
        print_every=int(os.environ.get("SO101_DVRK_PRINT_EVERY", "30")),
        limit_feedback_enabled=(
            _as_bool(os.environ.get("SO101_DVRK_LIMIT_FEEDBACK")) if "SO101_DVRK_LIMIT_FEEDBACK" in os.environ else None
        ),
        require_limit_preflight=(
            _as_bool(os.environ.get("SO101_DVRK_REQUIRE_PREFLIGHT"))
            if "SO101_DVRK_REQUIRE_PREFLIGHT" in os.environ
            else None
        ),
        limit_feedback_every=(
            int(os.environ["SO101_DVRK_LIMIT_FEEDBACK_EVERY"])
            if "SO101_DVRK_LIMIT_FEEDBACK_EVERY" in os.environ
            else None
        ),
        limit_feedback_max_step=(
            float(os.environ["SO101_DVRK_LIMIT_FEEDBACK_MAX_STEP"])
            if "SO101_DVRK_LIMIT_FEEDBACK_MAX_STEP" in os.environ
            else None
        ),
        limit_feedback_torque_limit=(
            float(os.environ["SO101_DVRK_SERVO_TORQUE_LIMIT"])
            if "SO101_DVRK_SERVO_TORQUE_LIMIT" in os.environ
            else None
        ),
        limit_feedback_acceleration=(
            float(os.environ["SO101_DVRK_SERVO_ACCELERATION"])
            if "SO101_DVRK_SERVO_ACCELERATION" in os.environ
            else None
        ),
        align_leader_on_start=(
            _as_bool(os.environ.get("SO101_DVRK_ALIGN_ON_START"))
            if "SO101_DVRK_ALIGN_ON_START" in os.environ
            else None
        ),
        alignment_max_step=(
            float(os.environ["SO101_DVRK_ALIGN_MAX_STEP"]) if "SO101_DVRK_ALIGN_MAX_STEP" in os.environ else None
        ),
        alignment_max_ticks=(
            int(os.environ["SO101_DVRK_ALIGN_MAX_TICKS"]) if "SO101_DVRK_ALIGN_MAX_TICKS" in os.environ else None
        ),
        alignment_max_delta=(
            float(os.environ["SO101_DVRK_ALIGN_MAX_DELTA"]) if "SO101_DVRK_ALIGN_MAX_DELTA" in os.environ else None
        ),
        alignment_block_extreme_targets=(
            _as_bool(os.environ.get("SO101_DVRK_ALIGN_BLOCK_EXTREMES"))
            if "SO101_DVRK_ALIGN_BLOCK_EXTREMES" in os.environ
            else None
        ),
        alignment_extreme_margin=(
            float(os.environ["SO101_DVRK_ALIGN_EXTREME_MARGIN"])
            if "SO101_DVRK_ALIGN_EXTREME_MARGIN" in os.environ
            else None
        ),
        alignment_hold_after_completion=(
            _as_bool(os.environ.get("SO101_DVRK_ALIGN_HOLD_AFTER"))
            if "SO101_DVRK_ALIGN_HOLD_AFTER" in os.environ
            else None
        ),
        gripper_closed_value=(
            float(os.environ["SO101_DVRK_GRIPPER_CLOSED"]) if "SO101_DVRK_GRIPPER_CLOSED" in os.environ else None
        ),
        manual_tool_yaw_deg=(
            float(os.environ["SO101_DVRK_TOOL_YAW"]) if "SO101_DVRK_TOOL_YAW" in os.environ else None
        ),
        manual_base_pitch_deg=(
            float(os.environ["SO101_DVRK_BASE_PITCH"]) if "SO101_DVRK_BASE_PITCH" in os.environ else None
        ),
        manual_y_offset_m=(
            float(os.environ["SO101_DVRK_Y_OFFSET"]) if "SO101_DVRK_Y_OFFSET" in os.environ else None
        ),
        psm_material_mode=(
            os.environ.get("SO101_DVRK_MATERIAL_MODE")
            or os.environ.get("SO101_DVRK_PSM_MATERIAL")
            or None
        ),
        preflight_max_ticks=(
            int(os.environ["SO101_DVRK_PREFLIGHT_MAX_TICKS"]) if "SO101_DVRK_PREFLIGHT_MAX_TICKS" in os.environ else None
        ),
    )


if __name__ == "__main__":
    main()
