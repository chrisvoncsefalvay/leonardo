"""Runtime pull-through/cinch monitor for the dVRK suturing scene."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any

from pxr import Gf, Sdf, Usd, UsdGeom


@dataclass
class SuturePullThroughState:
    enabled: bool
    pull_through_complete: bool
    ready_for_knot: bool
    pull_distance_m: float | None
    lateral_error_m: float | None
    pull_target_path: str
    pull_target_position: tuple[float, float, float] | None
    required_held_side: str
    held_sides: list[str]
    event_debug: dict[str, Any]
    warnings: list[str]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class SuturePullThroughRuntime:
    """Track post-exit suture pull-through before knot tying.

    This does not try to solve high-fidelity thread dynamics. It provides a
    deterministic task signal: after insertion and exit anchors exist, the
    configured gripper must pull the needle/thread past the exit point along the
    insertion-to-exit direction while staying close to that path.
    """

    def __init__(self, stage: Usd.Stage, cfg: dict[str, Any]):
        self.stage = stage
        self.cfg = cfg
        suture_cfg = cfg.get("suture_task", {})
        pull_cfg = suture_cfg.get("pull_through_runtime", {})
        stitch_cfg = suture_cfg.get("stitch_runtime", {})
        self.enabled = bool(pull_cfg.get("enabled", True))
        self.required_held_side = str(pull_cfg.get("required_held_side", stitch_cfg.get("required_held_side", "right")))
        self.min_pull_distance_m = float(pull_cfg.get("min_pull_distance_m", 0.035))
        self.max_lateral_error_m = float(pull_cfg.get("max_lateral_error_m", 0.025))
        self.require_exit_puncture = bool(pull_cfg.get("require_exit_puncture", True))
        self.require_thread_anchor = bool(pull_cfg.get("require_thread_anchor", True))
        self.pull_target_path = str(pull_cfg.get("pull_target", "/World/Task/SutureWorkflow/PullThroughTarget"))
        self.marker_paths = suture_cfg.get("goal_markers", {})
        self.needle_body = pull_cfg.get("needle_body") or stitch_cfg.get("needle_body") or self._find_primary_needle_body()
        self.pull_through_complete = False
        self.warnings: list[str] = []
        self.pull_target_position = self._ensure_pull_target_marker()
        self.state = self._make_state(None, None, [], {"reason": "not_evaluated"})
        self._author_state()

    def update(self, task_state: Any | None = None, stitch_state: Any | None = None) -> SuturePullThroughState:
        if not self.enabled:
            self.state = self._make_state(None, None, self._held_sides(task_state), {"reason": "disabled"})
            self._author_state()
            return self.state

        held_sides = self._held_sides(task_state)
        needle_pos = self._world_translation(self.needle_body)
        pull_distance, lateral_error = self._pull_metrics(needle_pos)
        event = self._evaluate_event(task_state, stitch_state, held_sides, pull_distance, lateral_error)
        self.pull_through_complete = self.pull_through_complete or bool(event["accepted"])
        ready_for_knot = self.pull_through_complete and self.required_held_side not in held_sides
        self.state = SuturePullThroughState(
            enabled=self.enabled,
            pull_through_complete=self.pull_through_complete,
            ready_for_knot=ready_for_knot,
            pull_distance_m=self._round_distance(pull_distance),
            lateral_error_m=self._round_distance(lateral_error),
            pull_target_path=self.pull_target_path,
            pull_target_position=self._round_vec(self.pull_target_position) if self.pull_target_position else None,
            required_held_side=self.required_held_side,
            held_sides=held_sides,
            event_debug=event,
            warnings=list(self.warnings),
        )
        self._author_state()
        return self.state

    def _evaluate_event(
        self,
        task_state: Any | None,
        stitch_state: Any | None,
        held_sides: list[str],
        pull_distance: float | None,
        lateral_error: float | None,
    ) -> dict[str, Any]:
        event = {
            "accepted": False,
            "reason": "not_evaluated",
            "pull_distance_m": self._round_distance(pull_distance),
            "lateral_error_m": self._round_distance(lateral_error),
            "required_held_side": self.required_held_side,
            "held_sides": held_sides,
            "exit_punctured": self._stitch_flag(stitch_state, "exit_punctured"),
            "thread_anchored_to_tissue": self._stitch_flag(stitch_state, "thread_anchored_to_tissue"),
            "task_phase": self._task_phase(task_state),
        }
        if self.require_exit_puncture and not event["exit_punctured"]:
            event["reason"] = "exit_not_punctured"
            return event
        if self.require_thread_anchor and not event["thread_anchored_to_tissue"]:
            event["reason"] = "thread_not_anchored"
            return event
        if self.required_held_side and self.required_held_side not in held_sides:
            event["reason"] = f"required_side_not_holding:{self.required_held_side}"
            return event
        if pull_distance is None or lateral_error is None:
            event["reason"] = "pull_metrics_unavailable"
            return event
        if lateral_error > self.max_lateral_error_m:
            event["reason"] = "outside_pull_corridor"
            return event
        if pull_distance < self.min_pull_distance_m:
            event["reason"] = "insufficient_pull_distance"
            return event
        event["accepted"] = True
        event["reason"] = "pull_through_distance_satisfied"
        return event

    def _pull_metrics(self, needle_pos: Gf.Vec3d | None) -> tuple[float | None, float | None]:
        if needle_pos is None:
            return None, None
        insertion = self._world_translation(self.marker_paths.get("insertion"))
        exit_pos = self._world_translation(self.marker_paths.get("exit"))
        if insertion is None or exit_pos is None:
            return None, None
        axis = exit_pos - insertion
        axis_len = axis.GetLength()
        if axis_len <= 1e-9:
            return None, None
        unit = axis / axis_len
        offset = needle_pos - exit_pos
        pull_distance = float(Gf.Dot(offset, unit))
        closest = exit_pos + unit * pull_distance
        lateral_error = (needle_pos - closest).GetLength()
        return pull_distance, lateral_error

    def _ensure_pull_target_marker(self) -> Gf.Vec3d | None:
        insertion = self._world_translation(self.marker_paths.get("insertion"))
        exit_pos = self._world_translation(self.marker_paths.get("exit"))
        if insertion is None or exit_pos is None:
            self._warn_once("pull-through markers unavailable")
            return None
        axis = exit_pos - insertion
        axis_len = axis.GetLength()
        if axis_len <= 1e-9:
            self._warn_once("insertion and exit markers are coincident")
            return None
        target = exit_pos + (axis / axis_len) * self.min_pull_distance_m
        prim = self.stage.GetPrimAtPath(self.pull_target_path)
        if not prim:
            xform = UsdGeom.Xform.Define(self.stage, self.pull_target_path)
            prim = xform.GetPrim()
        xformable = UsdGeom.Xformable(prim)
        xformable.ClearXformOpOrder()
        xformable.AddTranslateOp().Set(target)
        prim.CreateAttribute("dvrkLeIsaac:semantic", Sdf.ValueTypeNames.Token).Set("PullThroughTarget")
        prim.CreateAttribute("dvrkLeIsaac:minPullDistanceM", Sdf.ValueTypeNames.Float).Set(self.min_pull_distance_m)
        return target

    def _held_sides(self, task_state: Any | None) -> list[str]:
        held = getattr(task_state, "held_sides", None)
        if held is None and isinstance(task_state, dict):
            held = task_state.get("held_sides")
        return sorted(str(side) for side in (held or []))

    def _task_phase(self, task_state: Any | None) -> str | None:
        if task_state is None:
            return None
        if isinstance(task_state, dict):
            return task_state.get("phase")
        return getattr(task_state, "phase", None)

    def _stitch_flag(self, stitch_state: Any | None, name: str) -> bool:
        if stitch_state is None:
            return False
        if isinstance(stitch_state, dict):
            return bool(stitch_state.get(name, False))
        return bool(getattr(stitch_state, name, False))

    def _find_primary_needle_body(self) -> str | None:
        grasp_cfg = self.cfg.get("suture_task", {}).get("runtime_grasp", {})
        roots = grasp_cfg.get("needle_roots", ["/World/Task/NeedleThread"])
        for root_path in roots:
            root = self.stage.GetPrimAtPath(root_path)
            if not root:
                continue
            for prim in Usd.PrimRange(root):
                graspable = prim.GetAttribute("dvrkLeIsaac:graspable")
                if graspable and graspable.Get():
                    return str(prim.GetPath())
        return None

    def _world_translation(self, prim_path: str | None) -> Gf.Vec3d | None:
        if prim_path is None:
            return None
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()

    def _author_state(self) -> None:
        workflow = self.stage.GetPrimAtPath("/World/Task/SutureWorkflow")
        if not workflow:
            return
        workflow.CreateAttribute("dvrkLeIsaac:pullThroughEnabled", Sdf.ValueTypeNames.Bool).Set(self.state.enabled)
        workflow.CreateAttribute("dvrkLeIsaac:pullThroughComplete", Sdf.ValueTypeNames.Bool).Set(
            self.state.pull_through_complete
        )
        workflow.CreateAttribute("dvrkLeIsaac:readyForKnot", Sdf.ValueTypeNames.Bool).Set(self.state.ready_for_knot)
        workflow.CreateAttribute("dvrkLeIsaac:pullThroughTarget", Sdf.ValueTypeNames.String).Set(
            self.state.pull_target_path
        )
        if self.state.pull_distance_m is not None:
            workflow.CreateAttribute("dvrkLeIsaac:pullDistanceM", Sdf.ValueTypeNames.Float).Set(
                float(self.state.pull_distance_m)
            )
        if self.state.lateral_error_m is not None:
            workflow.CreateAttribute("dvrkLeIsaac:pullLateralErrorM", Sdf.ValueTypeNames.Float).Set(
                float(self.state.lateral_error_m)
            )

    def _make_state(
        self,
        pull_distance: float | None,
        lateral_error: float | None,
        held_sides: list[str],
        event_debug: dict[str, Any],
    ) -> SuturePullThroughState:
        return SuturePullThroughState(
            enabled=self.enabled,
            pull_through_complete=self.pull_through_complete,
            ready_for_knot=False,
            pull_distance_m=self._round_distance(pull_distance),
            lateral_error_m=self._round_distance(lateral_error),
            pull_target_path=self.pull_target_path,
            pull_target_position=self._round_vec(self.pull_target_position) if self.pull_target_position else None,
            required_held_side=self.required_held_side,
            held_sides=held_sides,
            event_debug=event_debug,
            warnings=list(self.warnings),
        )

    def _warn_once(self, message: str) -> None:
        if message not in self.warnings:
            self.warnings.append(message)

    def _round_distance(self, value: float | None) -> float | None:
        return None if value is None else round(float(value), 5)

    def _round_vec(self, value: Gf.Vec3d) -> tuple[float, float, float]:
        return tuple(round(float(value[i]), 5) for i in range(3))
