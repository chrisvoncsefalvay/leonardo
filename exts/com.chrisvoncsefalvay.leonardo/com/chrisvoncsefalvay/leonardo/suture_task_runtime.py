"""Runtime task-state monitor for the dVRK suturing scene."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any

from pxr import Gf, Sdf, Usd, UsdGeom


@dataclass
class SutureTaskState:
    phase: str
    held_sides: list[str]
    pickup_complete: bool
    handoff_complete: bool
    needle_at_insertion: bool
    needle_at_exit: bool
    needle_to_pickup_m: float | None
    needle_to_insertion_m: float | None
    needle_to_exit_m: float | None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class SutureTaskRuntime:
    """Track SutureBot-style task progress from USD state and runtime grasps."""

    def __init__(self, stage: Usd.Stage, cfg: dict[str, Any], grasp_runtime=None):
        self.stage = stage
        self.grasp_runtime = grasp_runtime
        suture_cfg = cfg.get("suture_task", {})
        self.phases = list(suture_cfg.get("phases", ["needle_pickup", "handoff", "needle_throw"]))
        monitor_cfg = suture_cfg.get("phase_monitor", {})
        self.target_threshold_m = float(monitor_cfg.get("target_threshold_m", 0.025))
        self.needle_body = self._find_primary_needle_body(cfg)
        self.marker_paths = suture_cfg.get("goal_markers", {})
        self.pickup_complete = False
        self.handoff_complete = False
        self.needle_at_insertion = False
        self.needle_at_exit = False
        self.state = self._make_state(self.phases[0] if self.phases else "needle_pickup", [])

    def update(self) -> SutureTaskState:
        held_sides = self._held_sides()
        distances = self._marker_distances()

        self.pickup_complete = self.pickup_complete or "left" in held_sides
        self.handoff_complete = self.handoff_complete or ("left" in held_sides and "right" in held_sides)
        insertion_dist = distances.get("insertion")
        exit_dist = distances.get("exit")
        self.needle_at_insertion = self.needle_at_insertion or self._within_threshold(insertion_dist)
        self.needle_at_exit = self.needle_at_exit or self._within_threshold(exit_dist)

        phase = self._phase_for(held_sides)
        self.state = SutureTaskState(
            phase=phase,
            held_sides=held_sides,
            pickup_complete=self.pickup_complete,
            handoff_complete=self.handoff_complete,
            needle_at_insertion=self.needle_at_insertion,
            needle_at_exit=self.needle_at_exit,
            needle_to_pickup_m=self._round_distance(distances.get("pickup")),
            needle_to_insertion_m=self._round_distance(insertion_dist),
            needle_to_exit_m=self._round_distance(exit_dist),
        )
        self._author_state()
        return self.state

    def summary(self) -> dict[str, Any]:
        return self.state.to_dict()

    def _phase_for(self, held_sides: list[str]) -> str:
        if self.needle_at_insertion and self.needle_at_exit:
            return self._phase_named("pull_through")
        if self.handoff_complete or "right" in held_sides:
            return self._phase_named("needle_throw")
        if self.pickup_complete:
            return self._phase_named("handoff")
        return self._phase_named("needle_pickup")

    def _phase_named(self, name: str) -> str:
        if not self.phases:
            return name
        return name if name in self.phases else self.phases[0]

    def _marker_distances(self) -> dict[str, float | None]:
        needle = self._world_translation(self.needle_body)
        if needle is None:
            return {"pickup": None, "insertion": None, "exit": None}
        return {
            "pickup": self._distance_to_marker(needle, "pickup"),
            "insertion": self._distance_to_marker(needle, "insertion"),
            "exit": self._distance_to_marker(needle, "exit"),
        }

    def _distance_to_marker(self, needle: Gf.Vec3d, marker_name: str) -> float | None:
        marker_path = self.marker_paths.get(marker_name)
        if marker_path is None:
            return None
        marker = self._world_translation(marker_path)
        if marker is None:
            return None
        return math.sqrt(sum((float(needle[i]) - float(marker[i])) ** 2 for i in range(3)))

    def _held_sides(self) -> list[str]:
        if self.grasp_runtime is not None and hasattr(self.grasp_runtime, "held_sides"):
            return self.grasp_runtime.held_sides()
        root = self.stage.GetPrimAtPath("/World/Task/RuntimeGrasps")
        if not root:
            return []
        sides: list[str] = []
        for prim in Usd.PrimRange(root):
            attr = prim.GetAttribute("dvrkLeIsaac:graspSide")
            if attr and attr.Get():
                sides.append(attr.Get())
        return sorted(set(sides))

    def _find_primary_needle_body(self, cfg: dict[str, Any]) -> str | None:
        grasp_cfg = cfg.get("suture_task", {}).get("runtime_grasp", {})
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

    def _author_state(self) -> None:
        workflow_path = "/World/Task/SutureWorkflow"
        prim = self.stage.GetPrimAtPath(workflow_path)
        if not prim:
            return
        prim.CreateAttribute("dvrkLeIsaac:currentPhase", Sdf.ValueTypeNames.Token).Set(self.state.phase)
        prim.CreateAttribute("dvrkLeIsaac:heldSides", Sdf.ValueTypeNames.StringArray).Set(self.state.held_sides)
        prim.CreateAttribute("dvrkLeIsaac:pickupComplete", Sdf.ValueTypeNames.Bool).Set(self.state.pickup_complete)
        prim.CreateAttribute("dvrkLeIsaac:handoffComplete", Sdf.ValueTypeNames.Bool).Set(self.state.handoff_complete)
        prim.CreateAttribute("dvrkLeIsaac:needleAtInsertion", Sdf.ValueTypeNames.Bool).Set(
            self.state.needle_at_insertion
        )
        prim.CreateAttribute("dvrkLeIsaac:needleAtExit", Sdf.ValueTypeNames.Bool).Set(self.state.needle_at_exit)

    def _world_translation(self, prim_path: str | None) -> Gf.Vec3d | None:
        if prim_path is None:
            return None
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()

    def _make_state(self, phase: str, held_sides: list[str]) -> SutureTaskState:
        return SutureTaskState(
            phase=phase,
            held_sides=held_sides,
            pickup_complete=False,
            handoff_complete=False,
            needle_at_insertion=False,
            needle_at_exit=False,
            needle_to_pickup_m=None,
            needle_to_insertion_m=None,
            needle_to_exit_m=None,
        )

    def _within_threshold(self, value: float | None) -> bool:
        return value is not None and value <= self.target_threshold_m

    def _round_distance(self, value: float | None) -> float | None:
        return None if value is None else round(float(value), 5)
