from __future__ import annotations

import gc
import importlib
import inspect
import json
import os
import site
import sys
import traceback
from pathlib import Path
from typing import Any

import omni.ext
import omni.kit.app
import omni.ui as ui
import omni.usd
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items

WINDOW_NAME = "LeOnardo"
WINDOW_SUBTITLE = "LeIsaac / LeRobot dVRK Teleop"
SIDE_OPTIONS = ("left", "right", "both")
TOOL_OPTIONS = (
    "Large Needle Driver",
    "Maryland Bipolar",
    "Cadiere Forceps",
    "Custom Tool",
)


def _find_setup_root() -> Path:
    for parent in Path(__file__).resolve().parents:
        if (parent / "configs" / "so101_dvrk_mapping.yaml").exists():
            return parent
    raise RuntimeError("Could not locate LeOnardo release root from extension path.")


ROOT = _find_setup_root()
RUNTIME = Path(__file__).resolve().parent
optional_lerobot_src = os.environ.get("LEONARDO_LEROBOT_SRC")
python_paths = [RUNTIME, Path(site.getusersitepackages())]
if optional_lerobot_src:
    python_paths.insert(1, Path(optional_lerobot_src))
for path in python_paths:
    path_str = str(path)
    if path_str not in sys.path:
        sys.path.insert(0, path_str)

import run_so101_bridge_in_app as bridge
_BRIDGE_START_PARAMS = inspect.signature(bridge.start_bridge).parameters
if (
    "psm_material_mode" not in _BRIDGE_START_PARAMS
    or "alignment_max_delta" not in _BRIDGE_START_PARAMS
    or "alignment_hold_after_completion" not in _BRIDGE_START_PARAMS
    or "connect_calibrate" not in _BRIDGE_START_PARAMS
    or "manual_tool_yaw_deg" not in _BRIDGE_START_PARAMS
    or "manual_base_pitch_deg" not in _BRIDGE_START_PARAMS
    or "manual_left_tool_yaw_deg" not in _BRIDGE_START_PARAMS
    or "manual_right_tool_yaw_deg" not in _BRIDGE_START_PARAMS
    or not hasattr(bridge, "hold_leader_current_pose")
    or not hasattr(bridge, "update_manual_dof_settings")
    or not hasattr(bridge, "start_leader_monitor")
    or not hasattr(bridge, "hold_monitor_current_pose")
    or not hasattr(bridge, "release_monitor_servos")
):
    bridge = importlib.reload(bridge)
from leonardo_config import save_teleop_config
from leonardo_action_sources import gripper_value_from_status
from leonardo_materials import (
    MATERIAL_MODE_LABELS,
    MATERIAL_MODE_OPTIONS,
    apply_psm_material_mode,
    material_label,
    material_mode_from_config,
    material_mode_index,
)
from leonardo_runtime_status import format_suture_runtime_status
from leonardo_view_presets import (
    LEONARDO_OVERVIEW_CAMERA,
    LEONARDO_REVERSE_CAMERA,
    apply_leonardo_view_stage,
)
from preflight_so101_physical_feedback import (
    available_serial_ports,
    configured_ports,
    inaccessible_ports_from_status,
    missing_ports_from_status,
    port_status,
    recommended_config_ports_from_status,
)


class Extension(omni.ext.IExt):
    def on_startup(self, ext_id: str) -> None:
        self._ext_id = ext_id
        self._window: ui.Window | None = None
        self._update_sub = None
        self._menu_items = [
            MenuItemDescription(
                name="Robotics",
                sub_menu=[MenuItemDescription(name=WINDOW_NAME, onclick_fn=lambda *_: self._show_window())],
            )
        ]
        add_menu_items(self._menu_items, "Tools")
        self._models: dict[str, Any] = {}
        self._labels: dict[str, ui.Label] = {}
        self._last_recommended_ports: dict[str, str] = {}
        self._scene_entries: list[dict[str, Any]] = []
        self._status_tick = 0
        self._viewport_windows: dict[str, Any] = {}
        self._manual_y_base_translates: dict[str, tuple[float, float, float]] = {}
        self._show_window()
        self._update_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._on_update,
            name="leonardo-ui",
        )

    def on_shutdown(self) -> None:
        self._update_sub = None
        if bridge.is_bridge_running():
            bridge.stop_bridge(reason="Bridge stopped because LeOnardo extension shut down.")
        if bridge.is_leader_monitor_running():
            bridge.stop_leader_monitor(reason="Leader monitor stopped because LeOnardo extension shut down.")
        remove_menu_items(self._menu_items, "Tools")
        self._window = None
        self._viewport_windows.clear()
        self._manual_y_base_translates.clear()
        self._models.clear()
        self._labels.clear()
        gc.collect()

    def _show_window(self) -> None:
        if self._window is None:
            self._window = ui.Window(
                WINDOW_NAME,
                width=680,
                height=860,
                visible=True,
                dockPreference=ui.DockPreference.RIGHT_BOTTOM,
            )
            self._build_ui()
        else:
            self._window.visible = True

    def _build_ui(self) -> None:
        cfg = self._load_config()
        teleop_cfg = cfg.get("teleoperation", {})
        limit_cfg = teleop_cfg.get("limit_feedback", {})
        motion_cfg = teleop_cfg.get("motion_feedback", {})
        manual_cfg = teleop_cfg.get("manual_control", {})
        gripper_cfg = teleop_cfg.get("gripper", {})
        left_cfg = teleop_cfg.get("left_so101", {})
        right_cfg = teleop_cfg.get("right_so101", {})
        self._scene_entries = self._task_scene_entries(cfg)

        with self._window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=8, height=0):
                    ui.Label(WINDOW_NAME, height=26, style={"font_size": 20})
                    ui.Label(WINDOW_SUBTITLE, height=20)
                    self._build_scene_section()
                    self._build_connection_section(teleop_cfg, left_cfg, right_cfg, limit_cfg)
                    self._build_manual_control_section(manual_cfg)
                    self._build_feedback_section(limit_cfg, motion_cfg, gripper_cfg)
                    self._build_mapper_section()
                    self._build_tool_section()
                    self._build_status_section()

    def _build_scene_section(self) -> None:
        cfg = self._load_config()
        material_index = material_mode_index(material_mode_from_config(cfg))
        with ui.CollapsableFrame("Scene", collapsed=False):
            with ui.VStack(spacing=6, height=0):
                labels = tuple(str(entry.get("label", entry.get("id", "Scene"))) for entry in self._scene_entries)
                self._models["scene"] = self._combo_row(
                    "Task",
                    labels or ("Suturing phantom",),
                    bridge.default_task_scene_index(cfg),
                )
                self._models["material"] = self._combo_row("PSM material", MATERIAL_MODE_LABELS, material_index)
                with ui.HStack(height=30, spacing=6):
                    ui.Button("Open Scene", clicked_fn=self._on_open_scene, tooltip="Open the selected LeOnardo task USD.")
                    ui.Button("Apply Material", clicked_fn=self._on_apply_material, tooltip="Switch PSM visual material mode.")
                    ui.Button("Dual View", clicked_fn=self._on_apply_view_preset, tooltip="Open task-focused LeOnardo viewport cameras.")
                self._labels["scene"] = ui.Label("Scene: ready", word_wrap=True)
                self._labels["material"] = ui.Label(f"Material: {material_label(material_mode_from_config(cfg))}", word_wrap=True)
                self._labels["view"] = ui.Label("View: ready", word_wrap=True)

    def _build_connection_section(
        self,
        teleop_cfg: dict[str, Any],
        left_cfg: dict[str, Any],
        right_cfg: dict[str, Any],
        limit_cfg: dict[str, Any],
    ) -> None:
        with ui.CollapsableFrame("Controller", collapsed=False):
            with ui.VStack(spacing=6, height=0):
                self._models["side"] = self._combo_row("Active side", SIDE_OPTIONS, 0)
                self._models["open_stage"] = self._check_row("Open scene on start", True)
                self._models["play_timeline"] = self._check_row("Play timeline", True)
                self._models["connect_calibrate"] = self._check_row(
                    "Connect calibrate",
                    bool(teleop_cfg.get("connect_calibrate", False)),
                )
                self._models["limit_feedback"] = self._check_row("Limit feedback", bool(limit_cfg.get("enabled", True)))
                self._models["require_preflight"] = self._check_row(
                    "Preflight before connect",
                    bool(limit_cfg.get("require_preflight", True)),
                )
                self._models["left_port"] = self._string_row("Left port", str(left_cfg.get("port", "")))
                self._models["right_port"] = self._string_row("Right port", str(right_cfg.get("port", "")))
                self._models["left_id"] = self._string_row("Left id", str(left_cfg.get("id", "left_leader")))
                self._models["right_id"] = self._string_row("Right id", str(right_cfg.get("id", "right_leader")))
                with ui.HStack(height=32, spacing=6):
                    ui.Button("Start", clicked_fn=self._on_start, tooltip="Connect leaders and start driving PSM targets.")
                    ui.Button("Start Held", clicked_fn=self._on_start_held, tooltip="Monitor, soft-hold the current leader pose, then start the bridge.")
                    ui.Button("Stop", clicked_fn=self._on_stop, tooltip="Disconnect leaders and release bridge callbacks.")
                    ui.Button("Save Config", clicked_fn=self._on_save_config, tooltip="Persist LeOnardo pane settings to YAML.")
                with ui.HStack(height=30, spacing=6):
                    ui.Button("Monitor Leader", clicked_fn=self._on_monitor_leader, tooltip="Read selected SO-101 motion without driving the PSMs.")
                    ui.Button("Zero Monitor", clicked_fn=self._on_zero_monitor, tooltip="Use the current leader pose as the monitor baseline.")
                    ui.Button("Stop Monitor", clicked_fn=self._on_stop_monitor, tooltip="Disconnect the leader monitor.")
                with ui.HStack(height=30, spacing=6):
                    ui.Button("Hold Monitor", clicked_fn=self._on_hold_monitor, tooltip="Soft-hold the monitored leader pose without driving PSMs.")
                    ui.Button("Release Monitor", clicked_fn=self._on_release_monitor, tooltip="Release monitor-mode leader torque.")
                self._labels["monitor"] = ui.Label("Monitor: idle", word_wrap=True)

    def _build_manual_control_section(self, manual_cfg: dict[str, Any]) -> None:
        with ui.CollapsableFrame("Manual DOF", collapsed=False):
            with ui.VStack(spacing=6, height=0):
                for side, label in (("left", "Left controller"), ("right", "Right controller")):
                    side_cfg = manual_cfg.get(side, manual_cfg) if isinstance(manual_cfg, dict) else {}
                    ui.Label(label, height=20)
                    self._models[f"manual_{side}_tool_yaw"] = self._float_slider_row(
                        "Tool yaw",
                        float(side_cfg.get("tool_yaw_deg", 0.0)) if isinstance(side_cfg, dict) else 0.0,
                        -90.0,
                        90.0,
                    )
                    self._models[f"manual_{side}_base_pitch"] = self._float_slider_row(
                        "Base pitch trim",
                        float(side_cfg.get("base_pitch_deg", 0.0)) if isinstance(side_cfg, dict) else 0.0,
                        -45.0,
                        45.0,
                    )
                    self._models[f"manual_{side}_y_offset"] = self._float_slider_row(
                        "PSM Y shift",
                        float(side_cfg.get("y_offset_m", 0.0)) if isinstance(side_cfg, dict) else 0.0,
                        -0.30,
                        0.30,
                    )
                with ui.HStack(height=30, spacing=6):
                    ui.Button("Apply Manual", clicked_fn=self._on_apply_manual_controls)
                    ui.Button("Reset Manual", clicked_fn=self._on_reset_manual_controls)
                self._labels["manual"] = ui.Label("Manual: left/right controls ready", word_wrap=True)

    def _build_feedback_section(
        self,
        limit_cfg: dict[str, Any],
        motion_cfg: dict[str, Any],
        gripper_cfg: dict[str, Any],
    ) -> None:
        with ui.CollapsableFrame("Feedback", collapsed=False):
            with ui.VStack(spacing=6, height=0):
                self._models["feedback_every"] = self._string_row(
                    "Feedback every",
                    str(limit_cfg.get("every_n_ticks", 3)),
                )
                self._models["max_step"] = self._string_row(
                    "Feedback step",
                    str(limit_cfg.get("max_step_per_update", 12.0)),
                )
                self._models["servo_torque"] = self._string_row(
                    "Servo stiffness",
                    str(motion_cfg.get("servo_torque_limit", 180.0)),
                )
                self._models["servo_accel"] = self._string_row(
                    "Servo accel",
                    str(motion_cfg.get("servo_acceleration", 30.0)),
                )
                self._models["align_on_start"] = self._check_row(
                    "Align on start",
                    bool(motion_cfg.get("align_on_start", False)),
                )
                self._models["align_hold_after"] = self._check_row(
                    "Hold after align",
                    bool(motion_cfg.get("align_hold_after_completion", True)),
                )
                self._models["align_step"] = self._string_row(
                    "Align step",
                    str(motion_cfg.get("align_max_step_per_update", 2.0)),
                )
                self._models["align_delta"] = self._string_row(
                    "Align max delta",
                    str(motion_cfg.get("align_max_delta_per_axis", 18.0)),
                )
                self._models["align_margin"] = self._string_row(
                    "Align limit margin",
                    str(motion_cfg.get("align_extreme_margin", 5.0)),
                )
                self._models["align_ticks"] = self._string_row(
                    "Align ticks",
                    str(motion_cfg.get("align_max_ticks", 120)),
                )
                self._models["gripper_closed"] = self._string_row(
                    "Gripper closed",
                    str(gripper_cfg.get("closed_value", 2.5)),
                )
                with ui.HStack(height=30, spacing=6):
                    ui.Button("Apply Feedback", clicked_fn=self._on_apply_feedback)
                    ui.Button("Zero Gripper", clicked_fn=self._on_zero_gripper)
                with ui.HStack(height=30, spacing=6):
                    ui.Button("Hold Current", clicked_fn=self._on_hold_leader)
                    ui.Button("Release Servos", clicked_fn=self._on_release_servos)
                    ui.Button("Guarded Align", clicked_fn=self._on_align_leader)
                    ui.Button("Cancel Align", clicked_fn=self._on_cancel_align)
                self._labels["feedback"] = ui.Label("Feedback: ready", word_wrap=True)

    def _build_mapper_section(self) -> None:
        with ui.CollapsableFrame("Mapper", collapsed=False):
            with ui.VStack(spacing=6, height=0):
                with ui.HStack(height=30, spacing=6):
                    ui.Button("Check Ports", clicked_fn=self._on_check_ports)
                    ui.Button("Use Stable Links", clicked_fn=self._on_use_stable_links)
                self._labels["ports"] = ui.Label("Ports: not checked", word_wrap=True)

    def _build_tool_section(self) -> None:
        with ui.CollapsableFrame("Tool Profile", collapsed=False):
            with ui.VStack(spacing=6, height=0):
                self._models["left_tool"] = self._combo_row("Left tool", TOOL_OPTIONS, 0)
                self._models["right_tool"] = self._combo_row("Right tool", TOOL_OPTIONS, 0)
                with ui.HStack(height=28, spacing=6):
                    ui.Button("Apply Profile", clicked_fn=self._on_apply_tool_profile)
                    ui.Button("Reset Profile", clicked_fn=self._on_reset_tool_profile)
                self._labels["tool"] = ui.Label("Tool profile: Large Needle Driver / Large Needle Driver", word_wrap=True)

    def _build_status_section(self) -> None:
        with ui.CollapsableFrame("Runtime", collapsed=False):
            with ui.VStack(spacing=5, height=0):
                self._labels["status"] = ui.Label("Bridge idle.", word_wrap=True)
                self._labels["tick"] = ui.Label("Tick: -")
                self._labels["connection"] = ui.Label("Connection: -", word_wrap=True)
                self._labels["leader_input"] = ui.Label("Leader input: -", word_wrap=True)
                self._labels["actions"] = ui.Label("Leader: -", word_wrap=True)
                self._labels["limits"] = ui.Label("Limits: -", word_wrap=True)
                self._labels["task"] = ui.Label("Task: -", word_wrap=True)
                self._labels["suture"] = ui.Label("Suture: -", word_wrap=True)

    def _combo_row(self, label: str, items: tuple[str, ...], default_index: int) -> ui.AbstractItemModel:
        with ui.HStack(height=26):
            ui.Label(label, width=130, alignment=ui.Alignment.LEFT_CENTER)
            return ui.ComboBox(default_index, *items, width=ui.Fraction(1)).model

    def _check_row(self, label: str, default: bool) -> ui.SimpleBoolModel:
        with ui.HStack(height=24):
            ui.Label(label, width=130, alignment=ui.Alignment.LEFT_CENTER)
            model = ui.SimpleBoolModel(default)
            ui.CheckBox(model=model, width=22)
            return model

    def _string_row(self, label: str, default: str) -> ui.AbstractValueModel:
        with ui.HStack(height=26):
            ui.Label(label, width=130, alignment=ui.Alignment.LEFT_CENTER)
            field = ui.StringField(width=ui.Fraction(1)).model
            field.set_value(default)
            return field

    def _float_slider_row(self, label: str, default: float, minimum: float, maximum: float) -> ui.SimpleFloatModel:
        with ui.HStack(height=28, spacing=6):
            ui.Label(label, width=130, alignment=ui.Alignment.LEFT_CENTER)
            model = ui.SimpleFloatModel(float(default))
            ui.FloatSlider(model=model, min=float(minimum), max=float(maximum), width=ui.Fraction(1))
            ui.FloatField(model=model, width=72)
            return model

    def _load_config(self) -> dict[str, Any]:
        try:
            return bridge.load_yaml(ROOT / "configs" / "so101_dvrk_mapping.yaml")
        except Exception:
            traceback.print_exc()
            return {}

    def _task_scene_entries(self, cfg: dict[str, Any]) -> list[dict[str, Any]]:
        entries = cfg.get("task_scenes") or []
        if not entries and cfg.get("scene", {}).get("usd"):
            entries = [
                {
                    "id": "suture",
                    "label": "Suturing phantom",
                    "usd": cfg["scene"]["usd"],
                    "runtime_grasp": True,
                    "suture_runtime": True,
                }
            ]
        return [dict(entry) for entry in entries]

    def _selected_side(self) -> str:
        model = self._models["side"]
        return SIDE_OPTIONS[model.get_item_value_model().as_int]

    def _selected_scene_entry(self) -> dict[str, Any]:
        if not self._scene_entries:
            self._scene_entries = self._task_scene_entries(self._load_config())
        index = self._models["scene"].get_item_value_model().as_int if "scene" in self._models else 0
        if not self._scene_entries:
            return {"id": "suture", "label": "Suturing phantom", "usd": "../scenes/dvrk_bimanual_psm_needle_phantom.usd"}
        return dict(self._scene_entries[max(0, min(index, len(self._scene_entries) - 1))])

    def _selected_material_mode(self) -> str:
        model = self._models["material"]
        index = max(0, min(model.get_item_value_model().as_int, len(MATERIAL_MODE_OPTIONS) - 1))
        return MATERIAL_MODE_OPTIONS[index][0]

    def _selected_tool(self, key: str) -> str:
        model = self._models[key]
        return TOOL_OPTIONS[model.get_item_value_model().as_int]

    def _model_string(self, key: str) -> str:
        return self._models[key].as_string.strip()

    def _model_bool(self, key: str) -> bool:
        return bool(self._models[key].as_bool)

    def _model_float(self, key: str, fallback: float) -> float:
        try:
            return float(self._model_string(key))
        except ValueError:
            return fallback

    def _model_number(self, key: str, fallback: float) -> float:
        model = self._models[key]
        if hasattr(model, "as_float"):
            return float(model.as_float)
        return self._model_float(key, fallback)

    def _manual_value(self, side: str, key: str) -> float:
        return self._model_number(f"manual_{side}_{key}", 0.0)

    def _manual_label_from_models(self) -> str:
        return (
            f"Manual: L yaw {self._manual_value('left', 'tool_yaw'):.1f} deg, "
            f"L pitch {self._manual_value('left', 'base_pitch'):.1f} deg, "
            f"L Y {self._manual_value('left', 'y_offset'):.3f} m; "
            f"R yaw {self._manual_value('right', 'tool_yaw'):.1f} deg, "
            f"R pitch {self._manual_value('right', 'base_pitch'):.1f} deg, "
            f"R Y {self._manual_value('right', 'y_offset'):.3f} m"
        )

    def _manual_label_from_status(self, manual: dict[str, Any]) -> str:
        left = manual.get("left", manual)
        right = manual.get("right", manual)
        return (
            f"Manual: L yaw {float(left.get('tool_yaw_deg', 0.0)):.1f} deg, "
            f"L pitch {float(left.get('base_pitch_deg', 0.0)):.1f} deg, "
            f"L Y {float(left.get('y_offset_m', 0.0)):.3f} m; "
            f"R yaw {float(right.get('tool_yaw_deg', 0.0)):.1f} deg, "
            f"R pitch {float(right.get('base_pitch_deg', 0.0)):.1f} deg, "
            f"R Y {float(right.get('y_offset_m', 0.0)):.3f} m"
        )

    def _model_int(self, key: str, fallback: int) -> int:
        try:
            return int(float(self._model_string(key)))
        except ValueError:
            return fallback

    def _active_sides(self) -> tuple[str, ...]:
        side = self._selected_side()
        return ("left", "right") if side == "both" else (side,)

    def _config_from_ui(self) -> dict[str, Any]:
        cfg = self._load_config()
        bridge.apply_teleop_overrides(
            cfg,
            self._selected_side(),
            left_port=self._model_string("left_port"),
            right_port=self._model_string("right_port"),
            left_leader_id=self._model_string("left_id"),
            right_leader_id=self._model_string("right_id"),
        )
        return cfg

    def _scene_path(self, cfg: dict[str, Any] | None = None) -> Path:
        entry = self._selected_scene_entry()
        usd = entry.get("usd") or (cfg or self._load_config())["scene"]["usd"]
        return (ROOT / "configs" / str(usd)).resolve()

    def _start_bridge_from_ui(self) -> None:
        scene_entry = self._selected_scene_entry()
        bridge.start_bridge(
            side=self._selected_side(),
            config_path=ROOT / "configs" / "so101_dvrk_mapping.yaml",
            scene_id=str(scene_entry.get("id", "")) or None,
            connect_calibrate=self._model_bool("connect_calibrate"),
            left_port=self._model_string("left_port"),
            right_port=self._model_string("right_port"),
            left_leader_id=self._model_string("left_id"),
            right_leader_id=self._model_string("right_id"),
            limit_feedback_enabled=self._model_bool("limit_feedback"),
            require_limit_preflight=self._model_bool("require_preflight"),
            limit_feedback_every=self._model_int("feedback_every", 3),
            limit_feedback_max_step=self._model_float("max_step", 12.0),
            limit_feedback_torque_limit=self._model_float("servo_torque", 180.0),
            limit_feedback_acceleration=self._model_float("servo_accel", 30.0),
            align_leader_on_start=self._model_bool("align_on_start"),
            alignment_max_step=self._model_float("align_step", 2.0),
            alignment_max_ticks=self._model_int("align_ticks", 120),
            alignment_max_delta=self._model_float("align_delta", 18.0),
            alignment_extreme_margin=self._model_float("align_margin", 5.0),
            alignment_hold_after_completion=self._model_bool("align_hold_after"),
            gripper_closed_value=self._model_float("gripper_closed", 2.5),
            manual_left_tool_yaw_deg=self._manual_value("left", "tool_yaw"),
            manual_left_base_pitch_deg=self._manual_value("left", "base_pitch"),
            manual_left_y_offset_m=self._manual_value("left", "y_offset"),
            manual_right_tool_yaw_deg=self._manual_value("right", "tool_yaw"),
            manual_right_base_pitch_deg=self._manual_value("right", "base_pitch"),
            manual_right_y_offset_m=self._manual_value("right", "y_offset"),
            psm_material_mode=self._selected_material_mode(),
            open_stage=self._model_bool("open_stage"),
            play_timeline=self._model_bool("play_timeline"),
        )
        if self._model_bool("open_stage"):
            self._apply_view_stage()
            self._apply_material_mode()

    def _on_start(self) -> None:
        try:
            self._start_bridge_from_ui()
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("status", f"Start failed: {exc}")

    def _on_start_held(self) -> None:
        try:
            if not bridge.is_leader_monitor_running():
                bridge.start_leader_monitor(
                    side=self._selected_side(),
                    config_path=ROOT / "configs" / "so101_dvrk_mapping.yaml",
                    connect_calibrate=self._model_bool("connect_calibrate"),
                    left_port=self._model_string("left_port"),
                    right_port=self._model_string("right_port"),
                    left_leader_id=self._model_string("left_id"),
                    right_leader_id=self._model_string("right_id"),
                )
            bridge.hold_monitor_current_pose()
            self._start_bridge_from_ui()
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("status", f"Start held failed: {exc}")

    def _on_stop(self) -> None:
        bridge.stop_bridge(reason="Bridge stopped from LeOnardo pane.")
        self._refresh_status()

    def _on_monitor_leader(self) -> None:
        try:
            status = bridge.start_leader_monitor(
                side=self._selected_side(),
                config_path=ROOT / "configs" / "so101_dvrk_mapping.yaml",
                connect_calibrate=self._model_bool("connect_calibrate"),
                left_port=self._model_string("left_port"),
                right_port=self._model_string("right_port"),
                left_leader_id=self._model_string("left_id"),
                right_leader_id=self._model_string("right_id"),
            )
            monitor = status.get("leader_monitor", {})
            self._set_label("monitor", f"Monitor: {monitor.get('message', 'running')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("monitor", f"Monitor: start failed: {exc}")

    def _on_zero_monitor(self) -> None:
        try:
            status = bridge.zero_leader_monitor()
            monitor = status.get("leader_monitor", {})
            self._set_label("monitor", f"Monitor: {monitor.get('message', 'zeroed')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("monitor", f"Monitor: zero failed: {exc}")

    def _on_stop_monitor(self) -> None:
        try:
            status = bridge.stop_leader_monitor(reason="Leader monitor stopped from LeOnardo pane.")
            monitor = status.get("leader_monitor", {})
            self._set_label("monitor", f"Monitor: {monitor.get('message', 'stopped')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("monitor", f"Monitor: stop failed: {exc}")

    def _on_hold_monitor(self) -> None:
        try:
            status = bridge.hold_monitor_current_pose()
            monitor = status.get("leader_monitor", {})
            self._set_label("monitor", f"Monitor: {monitor.get('message', 'hold enabled')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("monitor", f"Monitor: hold failed: {exc}")

    def _on_release_monitor(self) -> None:
        try:
            status = bridge.release_monitor_servos(reason="Leader monitor servos released from LeOnardo pane.")
            monitor = status.get("leader_monitor", {})
            self._set_label("monitor", f"Monitor: {monitor.get('message', 'released')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("monitor", f"Monitor: release failed: {exc}")

    def _on_open_scene(self) -> None:
        cfg = self._config_from_ui()
        scene_path = self._scene_path(cfg)
        if bridge.is_bridge_running():
            bridge.stop_bridge(reason="Bridge stopped before opening a new LeOnardo scene.")
        if not omni.usd.get_context().open_stage(str(scene_path)):
            self._set_label("status", f"Could not open scene: {scene_path}")
            return
        self._manual_y_base_translates.clear()
        view_msg = self._apply_view_stage()
        material_msg = self._apply_material_mode()
        scene_label = self._selected_scene_entry().get("label", scene_path.name)
        self._set_label("scene", f"Scene: {scene_label} {scene_path}")
        self._set_label("view", f"View: {view_msg}")
        self._set_label("status", f"Opened scene: {scene_path}; {material_msg}; {view_msg}")
        self._apply_manual_controls_to_current_stage()

    def _on_apply_material(self) -> None:
        try:
            message = self._apply_material_mode()
            self._set_label("material", f"Material: {message}")
        except Exception as exc:
            traceback.print_exc()
            self._set_label("material", f"Material: apply failed: {exc}")

    def _on_apply_view_preset(self) -> None:
        try:
            message = self._apply_view_stage()
            self._open_dual_viewports()
            self._set_label("view", f"View: {message}; dual viewports open")
        except Exception as exc:
            traceback.print_exc()
            self._set_label("view", f"View: preset failed: {exc}")

    def _on_apply_feedback(self) -> None:
        try:
            if not bridge.is_bridge_running():
                self._set_label("feedback", "Feedback: bridge idle; settings will apply on start or save")
                return
            bridge.update_motion_feedback_settings(
                limit_feedback_every=self._model_int("feedback_every", 3),
                limit_feedback_max_step=self._model_float("max_step", 12.0),
                servo_torque_limit=self._model_float("servo_torque", 180.0),
                servo_acceleration=self._model_float("servo_accel", 30.0),
                alignment_max_step=self._model_float("align_step", 2.0),
                alignment_max_ticks=self._model_int("align_ticks", 120),
                alignment_max_delta=self._model_float("align_delta", 18.0),
                alignment_extreme_margin=self._model_float("align_margin", 5.0),
                alignment_hold_after_completion=self._model_bool("align_hold_after"),
                gripper_closed_value=self._model_float("gripper_closed", 2.5),
            )
            self._set_label("feedback", "Feedback: settings applied")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("feedback", f"Feedback: apply failed: {exc}")

    def _on_apply_manual_controls(self) -> None:
        try:
            if bridge.is_bridge_running():
                bridge.update_manual_dof_settings(
                    left_tool_yaw_deg=self._manual_value("left", "tool_yaw"),
                    left_base_pitch_deg=self._manual_value("left", "base_pitch"),
                    left_y_offset_m=self._manual_value("left", "y_offset"),
                    right_tool_yaw_deg=self._manual_value("right", "tool_yaw"),
                    right_base_pitch_deg=self._manual_value("right", "base_pitch"),
                    right_y_offset_m=self._manual_value("right", "y_offset"),
                )
            else:
                self._apply_manual_controls_to_current_stage()
            self._set_label("manual", self._manual_label_from_models())
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("manual", f"Manual: apply failed: {exc}")

    def _on_reset_manual_controls(self) -> None:
        for side in ("left", "right"):
            self._models[f"manual_{side}_tool_yaw"].set_value(0.0)
            self._models[f"manual_{side}_base_pitch"].set_value(0.0)
            self._models[f"manual_{side}_y_offset"].set_value(0.0)
        self._on_apply_manual_controls()

    def _on_save_config(self) -> None:
        try:
            entry = self._selected_scene_entry()
            save_teleop_config(
                ROOT / "configs" / "so101_dvrk_mapping.yaml",
                scene_usd=str(entry.get("usd", "")) or None,
                left_port=self._model_string("left_port"),
                right_port=self._model_string("right_port"),
                left_id=self._model_string("left_id"),
                right_id=self._model_string("right_id"),
                connect_calibrate=self._model_bool("connect_calibrate"),
                limit_feedback=self._model_bool("limit_feedback"),
                require_preflight=self._model_bool("require_preflight"),
                every_n_ticks=self._model_int("feedback_every", 3),
                max_step_per_update=self._model_float("max_step", 12.0),
                servo_torque_limit=self._model_float("servo_torque", 180.0),
                servo_acceleration=self._model_float("servo_accel", 30.0),
                align_on_start=self._model_bool("align_on_start"),
                align_hold_after_completion=self._model_bool("align_hold_after"),
                align_max_step_per_update=self._model_float("align_step", 2.0),
                align_max_delta_per_axis=self._model_float("align_delta", 18.0),
                align_extreme_margin=self._model_float("align_margin", 5.0),
                align_max_ticks=self._model_int("align_ticks", 120),
                gripper_closed_value=self._model_float("gripper_closed", 2.5),
                manual_left_tool_yaw_deg=self._manual_value("left", "tool_yaw"),
                manual_left_base_pitch_deg=self._manual_value("left", "base_pitch"),
                manual_left_y_offset_m=self._manual_value("left", "y_offset"),
                manual_right_tool_yaw_deg=self._manual_value("right", "tool_yaw"),
                manual_right_base_pitch_deg=self._manual_value("right", "base_pitch"),
                manual_right_y_offset_m=self._manual_value("right", "y_offset"),
                psm_material_mode=self._selected_material_mode(),
            )
            self._set_label("feedback", "Feedback: config saved")
            self._set_label("scene", f"Scene: saved default {entry.get('label', entry.get('id', '-'))}")
        except Exception as exc:
            traceback.print_exc()
            self._set_label("feedback", f"Feedback: save failed: {exc}")

    def _on_align_leader(self) -> None:
        try:
            status = bridge.align_leader_to_stage_pose(
                max_step=self._model_float("align_step", 2.0),
                max_ticks=self._model_int("align_ticks", 120),
                hold_after_completion=self._model_bool("align_hold_after"),
            )
            self._set_label("feedback", f"Feedback: {status.get('message', 'leader alignment requested')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("feedback", f"Feedback: align failed: {exc}")

    def _on_cancel_align(self) -> None:
        try:
            status = bridge.cancel_leader_alignment()
            self._set_label("feedback", f"Feedback: {status.get('message', 'leader alignment cancelled')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("feedback", f"Feedback: cancel align failed: {exc}")

    def _on_hold_leader(self) -> None:
        try:
            status = bridge.hold_leader_current_pose()
            self._set_label("feedback", f"Feedback: {status.get('message', 'leader hold enabled')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("feedback", f"Feedback: hold failed: {exc}")

    def _on_release_servos(self) -> None:
        try:
            status = bridge.release_leader_servos()
            self._set_label("feedback", f"Feedback: {status.get('message', 'leader servos released')}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("feedback", f"Feedback: release failed: {exc}")

    def _on_zero_gripper(self) -> None:
        try:
            value = self._current_gripper_value()
            if value is None:
                self._set_label("feedback", "Feedback: no live gripper value to zero")
                return
            self._models["gripper_closed"].set_value(f"{value:.3f}")
            if bridge.is_bridge_running():
                bridge.update_motion_feedback_settings(gripper_closed_value=value)
            self._set_label("feedback", f"Feedback: gripper closed zero set to {value:.3f}")
            self._refresh_status()
        except Exception as exc:
            traceback.print_exc()
            self._set_label("feedback", f"Feedback: zero failed: {exc}")

    def _on_check_ports(self) -> None:
        try:
            cfg = self._config_from_ui()
            sides = self._active_sides()
            statuses = port_status(configured_ports(cfg, sides))
            self._last_recommended_ports = recommended_config_ports_from_status(statuses)
            present = available_serial_ports()
            missing = missing_ports_from_status(statuses)
            inaccessible = inaccessible_ports_from_status(statuses)
            lines = []
            for side in sides:
                status = statuses[side]
                flag = "ok" if status["present"] and status["read_write_access"] else "missing"
                if status["present"] and not status["read_write_access"]:
                    flag = "no rw access"
                stable = status["stable_links"][0] if status["stable_links"] else "-"
                lines.append(f"{side}: {flag} {status['port']} stable={stable}")
            if self._last_recommended_ports:
                lines.append(f"recommended: {self._last_recommended_ports}")
            if missing:
                lines.append(f"missing: {missing}")
            if inaccessible:
                lines.append(f"inaccessible: {inaccessible}")
            if present:
                lines.append(f"present: {present}")
            self._set_label("ports", "Ports: " + " | ".join(lines))
        except Exception as exc:
            traceback.print_exc()
            self._set_label("ports", f"Ports: check failed: {exc}")

    def _on_use_stable_links(self) -> None:
        if not self._last_recommended_ports:
            self._on_check_ports()
        for side, port in self._last_recommended_ports.items():
            key = f"{side}_port"
            if key in self._models:
                self._models[key].set_value(port)
        if self._last_recommended_ports:
            self._set_label("ports", f"Ports: applied stable links {self._last_recommended_ports}")

    def _on_apply_tool_profile(self) -> None:
        left_tool = self._selected_tool("left_tool")
        right_tool = self._selected_tool("right_tool")
        self._set_label("tool", f"Tool profile: {left_tool} / {right_tool}")

    def _on_reset_tool_profile(self) -> None:
        self._models["left_tool"].get_item_value_model().set_value(0)
        self._models["right_tool"].get_item_value_model().set_value(0)
        self._on_apply_tool_profile()

    def _apply_material_mode(self) -> str:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise RuntimeError("no USD stage is open")
        return apply_psm_material_mode(
            stage,
            self._robot_prim("left"),
            self._robot_prim("right"),
            self._selected_material_mode(),
        )

    def _apply_view_stage(self) -> str:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise RuntimeError("no USD stage is open")
        summary = apply_leonardo_view_stage(stage)
        return f"hidden {summary['hidden_camera_prims']} camera props"

    def _apply_manual_controls_to_current_stage(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise RuntimeError("no USD stage is open")
        cfg = self._config_from_ui()
        bridge.apply_manual_controls_to_stage(
            stage,
            cfg,
            self._active_sides(),
            left_tool_yaw_deg=self._manual_value("left", "tool_yaw"),
            left_base_pitch_deg=self._manual_value("left", "base_pitch"),
            left_y_offset_m=self._manual_value("left", "y_offset"),
            right_tool_yaw_deg=self._manual_value("right", "tool_yaw"),
            right_base_pitch_deg=self._manual_value("right", "base_pitch"),
            right_y_offset_m=self._manual_value("right", "y_offset"),
            manual_y_base_translates=self._manual_y_base_translates,
        )

    def _open_dual_viewports(self) -> None:
        import omni.kit.commands
        import omni.kit.viewport.utility as viewport_utils

        specs = (
            ("LeOnardo 45", LEONARDO_OVERVIEW_CAMERA, 880, 640, 40, 60),
            ("LeOnardo Task", LEONARDO_REVERSE_CAMERA, 880, 640, 940, 60),
        )
        for name, camera_path, width, height, pos_x, pos_y in specs:
            window = viewport_utils.create_viewport_window(
                name=name,
                width=width,
                height=height,
                position_x=pos_x,
                position_y=pos_y,
            )
            omni.kit.commands.execute("SetViewportCamera", camera_path=camera_path, viewport_api=window.viewport_api)
            self._viewport_windows[name] = window

    def _robot_prim(self, side: str) -> str:
        cfg = self._load_config()
        return str(cfg.get("scene", {}).get("robots", {}).get(side, {}).get("prim", ""))

    def _current_gripper_value(self) -> float | None:
        status = bridge.get_bridge_status()
        return gripper_value_from_status(status, self._active_sides())

    def _on_update(self, _event) -> None:
        self._status_tick += 1
        if self._status_tick % 15 == 0:
            self._refresh_status()

    def _refresh_status(self) -> None:
        status = bridge.get_bridge_status()
        self._set_label("status", str(status.get("message", "Bridge idle.")))
        self._set_label("tick", f"Tick: {status.get('tick', '-')}")
        self._set_label("connection", f"Connection: {self._format_connection(status)}")
        self._set_label("leader_input", f"Leader input: {self._format_leader_input(status.get('leader_input', {}))}")
        self._set_label("actions", f"Leader: {self._format_actions(status.get('last_actions', {}))}")
        self._set_label("limits", f"Limits: {self._format_limits(status)}")
        self._set_label("task", f"Task: {self._format_task(status.get('last_task', {}))}")
        self._set_label("suture", f"Suture: {format_suture_runtime_status(status)}")
        self._set_label("monitor", f"Monitor: {self._format_monitor(status.get('leader_monitor', {}))}")
        manual = status.get("manual_controls", {})
        if isinstance(manual, dict) and manual:
            self._set_label("manual", self._manual_label_from_status(manual))
        if status.get("material_message"):
            self._set_label("material", f"Material: {status['material_message']}")

    def _format_connection(self, status: dict[str, Any]) -> str:
        monitor_handoff = bool(status.get("monitor_handoff", False))
        payload = {
            "connect_calibrate": bool(status.get("connect_calibrate", False)),
            "calibrated": status.get("teleop_calibrated", {}),
        }
        if monitor_handoff:
            payload["monitor_handoff"] = True
        monitor = status.get("leader_monitor", {})
        if isinstance(monitor, dict) and monitor.get("running"):
            payload["monitor_calibrated"] = monitor.get("teleop_calibrated", {})
            payload["monitor_connect_calibrate"] = bool(monitor.get("connect_calibrate", False))
        if (
            not payload["connect_calibrate"]
            and not payload["calibrated"]
            and "monitor_calibrated" not in payload
            and not monitor_handoff
        ):
            return "-"
        return json.dumps(payload, sort_keys=True, separators=(",", ":"))

    def _format_leader_input(self, leader_input: Any) -> str:
        if not isinstance(leader_input, dict) or not leader_input:
            return "-"
        payload = {
            "changed": bool(leader_input.get("changed", False)),
            "stale": bool(leader_input.get("stale", False)),
            "since": leader_input.get("ticks_since_change", 0),
            "peak": leader_input.get("peak_abs_delta", 0.0),
            "sides": leader_input.get("changed_sides", []),
            "released_hold": leader_input.get("released_hold_sides", []),
            "empty": leader_input.get("empty_action_sides", []),
        }
        raw_keys = leader_input.get("raw_action_keys", [])
        if raw_keys:
            payload["raw_keys"] = raw_keys[:8]
        message = leader_input.get("message")
        compact = json.dumps(payload, sort_keys=True, separators=(",", ":"))
        return f"{message} {compact}" if message else compact

    def _format_actions(self, actions: Any) -> str:
        if not actions:
            return "-"
        try:
            return json.dumps(actions, sort_keys=True, separators=(",", ":"))
        except TypeError:
            return str(actions)

    def _format_limits(self, status: dict[str, Any]) -> str:
        active = status.get("limit_feedback_active_sides", [])
        hold = status.get("leader_hold_active_sides", [])
        feedback = status.get("last_limit_feedback", {})
        alignment = status.get("alignment", {})
        if not active and not hold and not feedback and not alignment:
            return "-"
        return json.dumps(
            {"active": active, "hold": hold, "feedback": feedback, "alignment": alignment},
            sort_keys=True,
            separators=(",", ":"),
        )

    def _format_monitor(self, monitor: Any) -> str:
        if not isinstance(monitor, dict) or not monitor.get("running"):
            if isinstance(monitor, dict):
                return str(monitor.get("message", "idle"))
            return "idle"
        payload = {
            "side": monitor.get("side"),
            "tick": monitor.get("tick"),
            "moving": bool(monitor.get("moving", False)),
            "peak": monitor.get("peak_abs_delta", 0.0),
            "sample_peak": monitor.get("sample_peak_abs_delta", 0.0),
            "deltas": monitor.get("deltas", {}),
            "sample": monitor.get("sample_deltas", {}),
            "empty": monitor.get("empty_action_sides", []),
            "hold": monitor.get("monitor_hold_active_sides", []),
        }
        raw_keys = monitor.get("raw_action_keys", [])
        if raw_keys:
            payload["raw_keys"] = raw_keys[:8]
        return json.dumps(payload, sort_keys=True, separators=(",", ":"))

    def _format_task(self, task: Any) -> str:
        if not task:
            return "-"
        if isinstance(task, dict):
            if task.get("task_id"):
                progress = task.get("progress", {})
                hits = task.get("target_hits", [])
                held = task.get("held_sides", "-")
                progress_text = json.dumps(progress, sort_keys=True, separators=(",", ":")) if progress else "-"
                complete = bool(progress.get("complete", False)) if isinstance(progress, dict) else False
                remaining = progress.get("remaining") if isinstance(progress, dict) else None
                remaining_text = f" remaining={remaining}" if remaining is not None else ""
                return (
                    f"task={task.get('task_id')} held={held} hits={len(hits)} "
                    f"complete={complete}{remaining_text} progress={progress_text}"
                )
            phase = task.get("phase", "-")
            held = task.get("held_by", task.get("held_sides", "-"))
            return f"phase={phase} held={held}"
        return str(task)

    def _set_label(self, key: str, text: str) -> None:
        label = self._labels.get(key)
        if label is not None:
            label.text = text
