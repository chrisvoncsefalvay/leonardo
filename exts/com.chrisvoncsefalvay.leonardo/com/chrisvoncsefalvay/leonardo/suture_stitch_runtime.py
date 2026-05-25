"""Runtime stitch anchors for the dVRK suturing scene.

This module bridges the current SutureBot task state to explicit USD/PhysX
attachment intent. When the held needle performs a puncture-window transition
through the insertion and exit target frames, it authors runtime anchor markers
and PhysxPhysicsAttachment prims that attach the particle-thread actor to the
deformable phantom actor.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

from pxr import Gf, Sdf, Usd, UsdGeom


@dataclass
class StitchAnchorState:
    name: str
    marker_path: str
    anchor_path: str
    tissue_actor: str
    attachment_path: str
    world_position: tuple[float, float, float]
    needle_distance_m: float | None
    event_source: str
    held_sides: list[str]
    lateral_distance_m: float | None
    surface_gap_m: float | None
    descent_m: float | None
    travel_from_insertion_m: float | None
    deformable_distance_m: float | None
    deformable_pair: str | None


@dataclass
class SutureStitchState:
    insertion_punctured: bool
    exit_punctured: bool
    thread_anchored_to_tissue: bool
    active_attachments: list[str] = field(default_factory=list)
    anchors: list[dict[str, Any]] = field(default_factory=list)
    event_debug: dict[str, dict[str, Any]] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class SutureStitchRuntime:
    """Create runtime stitch anchors between the suture thread and phantom."""

    def __init__(self, stage: Usd.Stage, cfg: dict[str, Any]):
        self.stage = stage
        self.cfg = cfg
        suture_cfg = cfg.get("suture_task", {})
        stitch_cfg = suture_cfg.get("stitch_runtime", {})
        monitor_cfg = suture_cfg.get("phase_monitor", {})
        self.target_threshold_m = float(
            stitch_cfg.get("target_threshold_m", monitor_cfg.get("target_threshold_m", 0.025))
        )
        self.event_mode = str(stitch_cfg.get("event_mode", "puncture_window"))
        self.required_held_side = stitch_cfg.get("required_held_side", "right")
        self.lateral_threshold_m = float(stitch_cfg.get("lateral_threshold_m", self.target_threshold_m))
        self.surface_proximity_m = float(stitch_cfg.get("surface_proximity_m", self.target_threshold_m))
        self.insertion_requires_descent = bool(stitch_cfg.get("insertion_requires_descent", True))
        self.descent_epsilon_m = float(stitch_cfg.get("descent_epsilon_m", 0.001))
        self.min_exit_travel_m = float(stitch_cfg.get("min_exit_travel_m", 0.02))
        self.require_deformable_proximity = bool(stitch_cfg.get("require_deformable_proximity", False))
        self.project_to_tissue_surface = bool(stitch_cfg.get("project_to_tissue_surface", True))
        self.thread_actor = stitch_cfg.get(
            "thread_actor", "/World/Task/NeedleThread/needle_thread/thread"
        )
        self.needle_body = stitch_cfg.get("needle_body") or self._find_primary_needle_body()
        self.marker_paths = suture_cfg.get("goal_markers", {})
        self.tissue_actors = {
            "insertion": "/World/Task/Phantom/Collisions/Collisions/CollisionBase",
            "exit": "/World/Task/Phantom/Collisions/Collisions/CollisionWalls",
            **stitch_cfg.get("tissue_actors", {}),
        }
        self.surface_reference = stitch_cfg.get("surface_reference", "/World/Task/Phantom")
        self.root_path = Sdf.Path(stitch_cfg.get("runtime_root", "/World/Task/RuntimeStitches"))
        self.punctured: dict[str, bool] = {"insertion": False, "exit": False}
        self.anchors: dict[str, StitchAnchorState] = {}
        self.event_debug: dict[str, dict[str, Any]] = {}
        self.warnings: list[str] = []
        self.previous_needle_position = self._world_translation(self.needle_body)

        UsdGeom.Scope.Define(stage, self.root_path)
        self.state = self._make_state()

    def update(self, task_state: Any | None = None, deformable_state: Any | None = None) -> SutureStitchState:
        needle_pos = self._world_translation(self.needle_body)
        distances = self._marker_distances(needle_pos)
        self._maybe_anchor("insertion", distances.get("insertion"), task_state, needle_pos, deformable_state)
        if self.punctured["insertion"]:
            self._maybe_anchor("exit", distances.get("exit"), task_state, needle_pos, deformable_state)
        self.previous_needle_position = needle_pos
        self.state = self._make_state()
        self._author_state()
        return self.state

    def clear(self) -> None:
        self.stage.RemovePrim(self.root_path)
        UsdGeom.Scope.Define(self.stage, self.root_path)
        self.punctured = {"insertion": False, "exit": False}
        self.anchors = {}
        self.event_debug = {}
        self.warnings = []
        self.previous_needle_position = self._world_translation(self.needle_body)
        self.state = self._make_state()
        self._author_state()

    def _maybe_anchor(
        self,
        name: str,
        distance_m: float | None,
        task_state: Any | None,
        needle_pos: Gf.Vec3d | None,
        deformable_state: Any | None,
    ) -> None:
        if self.punctured[name]:
            return
        event = self._evaluate_event(name, distance_m, task_state, needle_pos, deformable_state)
        self.event_debug[name] = event
        if not event["accepted"]:
            return
        marker_path = self.marker_paths.get(name)
        tissue_actor = self.tissue_actors.get(name)
        missing = self._missing_required_paths(marker_path, tissue_actor)
        if missing:
            self._warn_once(f"cannot create {name} stitch anchor; missing {', '.join(missing)}")
            return
        marker_pos = self._world_translation(marker_path)
        if marker_pos is None:
            self._warn_once(f"cannot create {name} stitch anchor; marker has no world transform: {marker_path}")
            return
        anchor_pos = self._surface_anchor_position(marker_pos)
        attachment_path = str(self.root_path.AppendChild(f"{name}_thread_tissue_attachment"))
        anchor_path = str(self.root_path.AppendChild(f"{name}_anchor"))

        self._define_anchor_marker(anchor_path, name, marker_path, tissue_actor, anchor_pos, distance_m, event)
        self._define_thread_tissue_attachment(attachment_path, tissue_actor, anchor_path, name)
        self.punctured[name] = True
        self.anchors[name] = StitchAnchorState(
            name=name,
            marker_path=marker_path,
            anchor_path=anchor_path,
            tissue_actor=tissue_actor,
            attachment_path=attachment_path,
            world_position=self._round_vec(anchor_pos),
            needle_distance_m=self._round_distance(distance_m),
            event_source=event["source"],
            held_sides=list(event["held_sides"]),
            lateral_distance_m=self._round_distance(event["lateral_distance_m"]),
            surface_gap_m=self._round_distance(event["surface_gap_m"]),
            descent_m=self._round_distance(event["descent_m"]),
            travel_from_insertion_m=self._round_distance(event["travel_from_insertion_m"]),
            deformable_distance_m=self._round_distance(event["deformable_distance_m"]),
            deformable_pair=event["deformable_pair"],
        )

    def _evaluate_event(
        self,
        name: str,
        distance_m: float | None,
        task_state: Any | None,
        needle_pos: Gf.Vec3d | None,
        deformable_state: Any | None,
    ) -> dict[str, Any]:
        held_sides = self._held_sides(task_state)
        deformable_sample = self._deformable_sample(name, deformable_state)
        event = {
            "name": name,
            "source": self.event_mode,
            "accepted": False,
            "reason": "not_evaluated",
            "held_sides": held_sides,
            "needle_distance_m": self._round_distance(distance_m),
            "lateral_distance_m": None,
            "surface_gap_m": None,
            "descent_m": None,
            "travel_from_insertion_m": None,
            "deformable_distance_m": self._deformable_distance(deformable_sample),
            "deformable_pair": name if deformable_sample is not None else None,
            "deformable_contact_like": self._deformable_contact_like(name, deformable_state, deformable_sample),
        }
        if self.event_mode in {"marker_distance", "target_distance"}:
            task_reached = bool(getattr(task_state, f"needle_at_{name}", False))
            accepted = task_reached or (distance_m is not None and distance_m <= self.target_threshold_m)
            event["accepted"] = accepted
            event["reason"] = "target_reached" if accepted else "outside_target_threshold"
            return event
        if self.event_mode != "puncture_window":
            event["reason"] = f"unsupported_event_mode:{self.event_mode}"
            return event
        if self.required_held_side and self.required_held_side not in held_sides:
            event["reason"] = f"required_side_not_holding:{self.required_held_side}"
            return event
        if needle_pos is None:
            event["reason"] = "needle_position_unavailable"
            return event
        if distance_m is None or distance_m > self.target_threshold_m:
            event["reason"] = "outside_target_threshold"
            return event
        marker_path = self.marker_paths.get(name)
        marker_pos = self._world_translation(marker_path)
        if marker_pos is None:
            event["reason"] = "marker_position_unavailable"
            return event
        lateral_distance = math.hypot(float(needle_pos[0]) - float(marker_pos[0]), float(needle_pos[1]) - float(marker_pos[1]))
        event["lateral_distance_m"] = self._round_distance(lateral_distance)
        if lateral_distance > self.lateral_threshold_m:
            event["reason"] = "outside_lateral_threshold"
            return event
        surface_top = self._bbox_top(self.surface_reference)
        if surface_top is not None:
            surface_gap = float(needle_pos[2]) - surface_top
            event["surface_gap_m"] = self._round_distance(surface_gap)
            if abs(surface_gap) > self.surface_proximity_m:
                event["reason"] = "outside_surface_proximity"
                return event
        if name == "insertion" and self.insertion_requires_descent:
            descent = 0.0
            if self.previous_needle_position is not None:
                descent = float(self.previous_needle_position[2]) - float(needle_pos[2])
            event["descent_m"] = self._round_distance(descent)
            if descent < self.descent_epsilon_m:
                event["reason"] = "insufficient_descent"
                return event
        if name == "exit":
            insertion_marker = self._world_translation(self.marker_paths.get("insertion"))
            if insertion_marker is not None:
                travel = math.hypot(
                    float(needle_pos[0]) - float(insertion_marker[0]),
                    float(needle_pos[1]) - float(insertion_marker[1]),
                )
                event["travel_from_insertion_m"] = self._round_distance(travel)
                if travel < self.min_exit_travel_m:
                    event["reason"] = "insufficient_exit_travel"
                    return event
        if self.require_deformable_proximity and not event["deformable_contact_like"]:
            if deformable_state is None:
                event["reason"] = "deformable_state_unavailable"
            elif deformable_sample is None:
                event["reason"] = "deformable_pair_unavailable"
            else:
                event["reason"] = "outside_deformable_proximity"
            return event
        event["accepted"] = True
        event["reason"] = (
            "puncture_window_and_deformable_proximity_satisfied"
            if self.require_deformable_proximity
            else "puncture_window_satisfied"
        )
        return event

    def _define_anchor_marker(
        self,
        anchor_path: str,
        name: str,
        marker_path: str,
        tissue_actor: str,
        world_position: Gf.Vec3d,
        distance_m: float | None,
        event: dict[str, Any],
    ) -> None:
        xform = UsdGeom.Xform.Define(self.stage, anchor_path)
        xformable = UsdGeom.Xformable(xform.GetPrim())
        xformable.ClearXformOpOrder()
        xformable.AddTranslateOp().Set(world_position)
        prim = xform.GetPrim()
        prim.CreateAttribute("dvrkLeIsaac:stitchEvent", Sdf.ValueTypeNames.Token).Set(name)
        prim.CreateAttribute("dvrkLeIsaac:sourceMarker", Sdf.ValueTypeNames.String).Set(marker_path)
        prim.CreateAttribute("dvrkLeIsaac:tissueActor", Sdf.ValueTypeNames.String).Set(tissue_actor)
        prim.CreateAttribute("dvrkLeIsaac:threadActor", Sdf.ValueTypeNames.String).Set(self.thread_actor)
        prim.CreateAttribute("dvrkLeIsaac:needleDistanceM", Sdf.ValueTypeNames.Float).Set(
            -1.0 if distance_m is None else float(distance_m)
        )
        prim.CreateAttribute("dvrkLeIsaac:stitchEventSource", Sdf.ValueTypeNames.Token).Set(event["source"])
        prim.CreateAttribute("dvrkLeIsaac:stitchEventReason", Sdf.ValueTypeNames.String).Set(event["reason"])
        prim.CreateAttribute("dvrkLeIsaac:heldSides", Sdf.ValueTypeNames.StringArray).Set(event["held_sides"])
        if event["lateral_distance_m"] is not None:
            prim.CreateAttribute("dvrkLeIsaac:lateralDistanceM", Sdf.ValueTypeNames.Float).Set(
                float(event["lateral_distance_m"])
            )
        if event["surface_gap_m"] is not None:
            prim.CreateAttribute("dvrkLeIsaac:surfaceGapM", Sdf.ValueTypeNames.Float).Set(float(event["surface_gap_m"]))
        if event["descent_m"] is not None:
            prim.CreateAttribute("dvrkLeIsaac:descentM", Sdf.ValueTypeNames.Float).Set(float(event["descent_m"]))
        if event["travel_from_insertion_m"] is not None:
            prim.CreateAttribute("dvrkLeIsaac:travelFromInsertionM", Sdf.ValueTypeNames.Float).Set(
                float(event["travel_from_insertion_m"])
            )
        if event["deformable_distance_m"] is not None:
            prim.CreateAttribute("dvrkLeIsaac:deformableDistanceM", Sdf.ValueTypeNames.Float).Set(
                float(event["deformable_distance_m"])
            )
        if event["deformable_pair"] is not None:
            prim.CreateAttribute("dvrkLeIsaac:deformablePair", Sdf.ValueTypeNames.String).Set(
                str(event["deformable_pair"])
            )

    def _define_thread_tissue_attachment(
        self, attachment_path: str, tissue_actor: str, anchor_path: str, name: str
    ) -> None:
        prim = self.stage.DefinePrim(attachment_path, "PhysxPhysicsAttachment")
        prim.CreateRelationship("actor0").SetTargets([Sdf.Path(self.thread_actor)])
        prim.CreateRelationship("actor1").SetTargets([Sdf.Path(tissue_actor)])
        prim.CreateRelationship("physxAutoAttachment:maskShapes").SetTargets([Sdf.Path(tissue_actor)])
        prim.CreateAttribute("physxAutoAttachment:enableRigidSurfaceAttachments", Sdf.ValueTypeNames.Bool).Set(True)
        prim.CreateAttribute("physxAutoAttachment:enableDeformableSurfaceAttachments", Sdf.ValueTypeNames.Bool).Set(
            True
        )
        prim.CreateAttribute("physxAutoAttachment:minHairRoots", Sdf.ValueTypeNames.UInt).Set(1)
        prim.CreateAttribute("physxAutoAttachment:maxHairRoots", Sdf.ValueTypeNames.UInt).Set(32)
        prim.CreateAttribute("dvrkLeIsaac:stitchEvent", Sdf.ValueTypeNames.Token).Set(name)
        prim.CreateAttribute("dvrkLeIsaac:attachmentKind", Sdf.ValueTypeNames.Token).Set("thread_tissue")
        prim.CreateAttribute("dvrkLeIsaac:anchorMarker", Sdf.ValueTypeNames.String).Set(anchor_path)
        prim.CreateAttribute("dvrkLeIsaac:stitchEventSource", Sdf.ValueTypeNames.Token).Set(self.event_mode)

    def _deformable_sample(self, name: str, deformable_state: Any | None) -> dict[str, Any] | None:
        if deformable_state is None:
            return None
        payload = deformable_state.to_dict() if hasattr(deformable_state, "to_dict") else dict(deformable_state)
        for sample in payload.get("samples", []):
            if sample.get("name") == name:
                return sample
        return None

    def _deformable_contact_like(
        self, name: str, deformable_state: Any | None, sample: dict[str, Any] | None
    ) -> bool:
        if deformable_state is None:
            return False
        payload = deformable_state.to_dict() if hasattr(deformable_state, "to_dict") else dict(deformable_state)
        return name in payload.get("active_pairs", []) or bool(sample and sample.get("contact_like"))

    def _deformable_distance(self, sample: dict[str, Any] | None) -> float | None:
        if not sample:
            return None
        value = sample.get("nearest_distance_m")
        return None if value is None else float(value)

    def _missing_required_paths(self, marker_path: str | None, tissue_actor: str | None) -> list[str]:
        required = {
            "needle_body": self.needle_body,
            "thread_actor": self.thread_actor,
            "target_marker": marker_path,
            "tissue_actor": tissue_actor,
        }
        return [label for label, path in required.items() if not path or not self.stage.GetPrimAtPath(path)]

    def _marker_distances(self, needle: Gf.Vec3d | None) -> dict[str, float | None]:
        return {
            "insertion": self._distance_to_marker(needle, "insertion"),
            "exit": self._distance_to_marker(needle, "exit"),
        }

    def _distance_to_marker(self, needle: Gf.Vec3d | None, marker_name: str) -> float | None:
        if needle is None:
            return None
        marker_path = self.marker_paths.get(marker_name)
        if marker_path is None:
            return None
        marker = self._world_translation(marker_path)
        if marker is None:
            return None
        return math.sqrt(sum((float(needle[i]) - float(marker[i])) ** 2 for i in range(3)))

    def _surface_anchor_position(self, marker_pos: Gf.Vec3d) -> Gf.Vec3d:
        if not self.project_to_tissue_surface:
            return marker_pos
        surface = self._bbox_top(self.surface_reference)
        if surface is None:
            return marker_pos
        return Gf.Vec3d(float(marker_pos[0]), float(marker_pos[1]), surface)

    def _bbox_top(self, prim_path: str) -> float | None:
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
            useExtentsHint=True,
        )
        return float(cache.ComputeWorldBound(prim).ComputeAlignedBox().GetMax()[2])

    def _world_translation(self, prim_path: str | None) -> Gf.Vec3d | None:
        if prim_path is None:
            return None
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()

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

    def _held_sides(self, task_state: Any | None) -> list[str]:
        held = getattr(task_state, "held_sides", None)
        if held is None and isinstance(task_state, dict):
            held = task_state.get("held_sides")
        return sorted(str(side) for side in (held or []))

    def _make_state(self) -> SutureStitchState:
        anchor_payloads = [asdict(anchor) for anchor in self.anchors.values()]
        active_attachments = [anchor["attachment_path"] for anchor in anchor_payloads]
        return SutureStitchState(
            insertion_punctured=self.punctured["insertion"],
            exit_punctured=self.punctured["exit"],
            thread_anchored_to_tissue=bool(active_attachments),
            active_attachments=active_attachments,
            anchors=anchor_payloads,
            event_debug=dict(self.event_debug),
            warnings=list(self.warnings),
        )

    def _author_state(self) -> None:
        workflow = self.stage.GetPrimAtPath("/World/Task/SutureWorkflow")
        if not workflow:
            return
        workflow.CreateAttribute("dvrkLeIsaac:stitchInsertionPunctured", Sdf.ValueTypeNames.Bool).Set(
            self.state.insertion_punctured
        )
        workflow.CreateAttribute("dvrkLeIsaac:stitchExitPunctured", Sdf.ValueTypeNames.Bool).Set(
            self.state.exit_punctured
        )
        workflow.CreateAttribute("dvrkLeIsaac:threadAnchoredToTissue", Sdf.ValueTypeNames.Bool).Set(
            self.state.thread_anchored_to_tissue
        )
        workflow.CreateAttribute("dvrkLeIsaac:activeStitchAttachments", Sdf.ValueTypeNames.StringArray).Set(
            self.state.active_attachments
        )
        workflow.CreateAttribute("dvrkLeIsaac:stitchAnchorCount", Sdf.ValueTypeNames.Int).Set(len(self.anchors))
        workflow.CreateAttribute("dvrkLeIsaac:stitchEventMode", Sdf.ValueTypeNames.Token).Set(self.event_mode)

    def _warn_once(self, message: str) -> None:
        if message not in self.warnings:
            self.warnings.append(message)

    def _round_distance(self, value: float | None) -> float | None:
        return None if value is None else round(float(value), 5)

    def _round_vec(self, value: Gf.Vec3d) -> tuple[float, float, float]:
        return tuple(round(float(value[i]), 5) for i in range(3))
