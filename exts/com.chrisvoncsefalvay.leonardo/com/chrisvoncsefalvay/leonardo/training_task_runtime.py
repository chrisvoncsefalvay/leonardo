"""Runtime state for simple LeOnardo training scenes.

These scenes are deliberately lighter than suturing. They still need enough
runtime state to be useful during teleop: what is graspable, what is held, and
whether the task object has reached a target/peg/stretch condition.
"""

from __future__ import annotations

import math
import json
from dataclasses import asdict, dataclass, field
from typing import Any

from pxr import Gf, Sdf, Usd, UsdGeom


@dataclass
class TrainingTaskState:
    task_id: str
    label: str
    object_count: int
    held_sides: list[str] = field(default_factory=list)
    held_objects: dict[str, str] = field(default_factory=dict)
    target_hits: list[str] = field(default_factory=list)
    progress: dict[str, Any] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class TrainingTaskRuntime:
    def __init__(self, stage: Usd.Stage, cfg: dict[str, Any], grasp_runtime=None):
        self.stage = stage
        self.cfg = cfg
        self.grasp_runtime = grasp_runtime
        self.scene_cfg = dict(cfg.get("_active_task_scene", {}))
        self.task_id = str(self.scene_cfg.get("id", "training"))
        self.label = str(self.scene_cfg.get("label", self.task_id))
        self.root_path = str(self.scene_cfg.get("task_root", "/World/Task/TrainingObjects"))
        self.root = self.stage.GetPrimAtPath(self.root_path)
        self.warnings: list[str] = []
        self.graspable_paths = self._find_graspables()
        self.state = self._make_state([], {}, [], {})
        self._author_state()

    def update(self) -> TrainingTaskState:
        held_objects = self._held_objects()
        held_sides = sorted(held_objects)
        target_hits: list[str] = []
        progress: dict[str, Any] = {}

        if self.task_id == "pick_place":
            target_hits, progress = self._pick_place_progress()
        elif self.task_id == "pegboard":
            target_hits, progress = self._pegboard_progress()
        elif self.task_id == "hook_peg_place":
            target_hits, progress = self._hook_peg_place_progress()
        elif self.task_id == "band_stretch":
            target_hits, progress = self._band_stretch_progress()
        else:
            progress = {"mode": "free_practice"}

        self.state = self._make_state(held_sides, held_objects, target_hits, progress)
        self._author_state()
        return self.state

    def _make_state(
        self,
        held_sides: list[str],
        held_objects: dict[str, str],
        target_hits: list[str],
        progress: dict[str, Any],
    ) -> TrainingTaskState:
        return TrainingTaskState(
            task_id=self.task_id,
            label=self.label,
            object_count=len(self.graspable_paths),
            held_sides=held_sides,
            held_objects=held_objects,
            target_hits=target_hits,
            progress=progress,
            warnings=list(self.warnings),
        )

    def _find_graspables(self) -> list[str]:
        root = self.stage.GetPrimAtPath(self.root_path)
        if not root:
            self._warn_once(f"missing training task root: {self.root_path}")
            return []
        paths: list[str] = []
        for prim in Usd.PrimRange(root):
            graspable = prim.GetAttribute("dvrkLeIsaac:graspable")
            if graspable and graspable.Get():
                paths.append(str(prim.GetPath()))
        return sorted(paths)

    def _held_objects(self) -> dict[str, str]:
        held: dict[str, str] = {}
        if self.grasp_runtime is None or not hasattr(self.grasp_runtime, "held_needle_for_side"):
            return held
        for side in ("left", "right"):
            obj = self.grasp_runtime.held_needle_for_side(side)
            if obj:
                held[side] = obj
        return held

    def _pick_place_progress(self) -> tuple[list[str], dict[str, Any]]:
        targets = self._children_matching("Target")
        hits = []
        for obj_path in self.graspable_paths:
            obj_pos = self._world_translation(obj_path)
            if obj_pos is None:
                continue
            nearest_name, nearest_dist = self._nearest(obj_pos, targets)
            if nearest_name is not None and nearest_dist is not None and nearest_dist <= 0.045:
                hits.append(f"{self._short_name(obj_path)}->{nearest_name}")
        placed = len(set(hits))
        required = min(len(self.graspable_paths), len(targets))
        return sorted(hits), {
            "placed": placed,
            "targets": len(targets),
            "objects": len(self.graspable_paths),
            "required": required,
            "remaining": max(0, required - placed),
            "complete": bool(required and placed >= required),
        }

    def _pegboard_progress(self) -> tuple[list[str], dict[str, Any]]:
        pegs = self._children_matching("Peg_")
        hits = []
        for obj_path in self.graspable_paths:
            obj_pos = self._world_translation(obj_path)
            if obj_pos is None:
                continue
            nearest_name, nearest_dist = self._nearest(obj_pos, pegs)
            if nearest_name is not None and nearest_dist is not None and nearest_dist <= 0.026:
                hits.append(f"{self._short_name(obj_path)}->{nearest_name}")
        rings_on_pegs = len(set(hits))
        required = min(len(self.graspable_paths), len(pegs))
        return sorted(hits), {
            "rings_on_pegs": rings_on_pegs,
            "rings": len(self.graspable_paths),
            "pegs": len(pegs),
            "required": required,
            "remaining": max(0, required - rings_on_pegs),
            "complete": bool(required and rings_on_pegs >= required),
        }

    def _hook_peg_place_progress(self) -> tuple[list[str], dict[str, Any]]:
        holes = self._children_matching("Hole_")
        hits = []
        for obj_path in self.graspable_paths:
            obj_pos = self._world_translation(obj_path)
            if obj_pos is None:
                continue
            nearest_name, nearest_dist = self._nearest(obj_pos, holes)
            if nearest_name is not None and nearest_dist is not None and nearest_dist <= 0.035:
                hits.append(f"{self._short_name(obj_path)}->{nearest_name}")
        pegs_in_holes = len(set(hits))
        required = min(len(self.graspable_paths), len(holes))
        return sorted(hits), {
            "pegs_in_holes": pegs_in_holes,
            "pegs": len(self.graspable_paths),
            "holes": len(holes),
            "required": required,
            "remaining": max(0, required - pegs_in_holes),
            "complete": bool(required and pegs_in_holes >= required),
        }

    def _band_stretch_progress(self) -> tuple[list[str], dict[str, Any]]:
        left = self._world_translation(f"{self.root_path}/LeftBandHandle")
        right = self._world_translation(f"{self.root_path}/RightBandHandle")
        if left is None or right is None:
            return [], {"span_m": 0.0, "handles": 0, "complete": False}

        self._update_band_proxy(left, right)
        span = self._distance(left, right)
        pegs = self._children_matching("BandPeg_")
        hits = []
        for name, pos in (("left", left), ("right", right)):
            nearest_name, nearest_dist = self._nearest(pos, pegs)
            if nearest_name is not None and nearest_dist is not None and nearest_dist <= 0.032:
                hits.append(f"{name}->{nearest_name}")
        distinct_pegs = {hit.split("->", 1)[1] for hit in hits}
        complete = len(hits) == 2 and len(distinct_pegs) == 2
        return sorted(hits), {
            "span_m": round(span, 5),
            "handles_on_pegs": len(hits),
            "distinct_pegs": len(distinct_pegs),
            "pegs": len(pegs),
            "remaining": max(0, 2 - len(hits)),
            "complete": complete,
        }

    def _update_band_proxy(self, left: Gf.Vec3d, right: Gf.Vec3d) -> None:
        center_x = (float(left[0]) + float(right[0])) * 0.5
        center_y = (float(left[1]) + float(right[1])) * 0.5
        center_z = (float(left[2]) + float(right[2])) * 0.5
        x_min = min(float(left[0]), float(right[0]))
        x_max = max(float(left[0]), float(right[0]))
        half_y = max(abs(float(left[1]) - float(right[1])) * 0.5, 0.030)
        x_len = max(x_max - x_min, 0.016)
        y_len = max(half_y * 2.0, 0.016)
        z = center_z - 0.003
        self._set_cube_xform(
            f"{self.root_path}/ElasticBandProxy/SegmentTop",
            (center_x, center_y + half_y, z),
            (x_len, 0.003, 0.003),
        )
        self._set_cube_xform(
            f"{self.root_path}/ElasticBandProxy/SegmentBottom",
            (center_x, center_y - half_y, z),
            (x_len, 0.003, 0.003),
        )
        self._set_cube_xform(
            f"{self.root_path}/ElasticBandProxy/SegmentLeft",
            (x_min, center_y, z),
            (0.003, y_len, 0.003),
        )
        self._set_cube_xform(
            f"{self.root_path}/ElasticBandProxy/SegmentRight",
            (x_max, center_y, z),
            (0.003, y_len, 0.003),
        )

    def _children_matching(self, token: str) -> dict[str, Gf.Vec3d]:
        root = self.stage.GetPrimAtPath(self.root_path)
        if not root:
            return {}
        out: dict[str, Gf.Vec3d] = {}
        for prim in root.GetChildren():
            if token not in prim.GetName():
                continue
            pos = self._world_translation(str(prim.GetPath()))
            if pos is not None:
                out[prim.GetName()] = pos
        return out

    def _nearest(self, pos: Gf.Vec3d, candidates: dict[str, Gf.Vec3d]) -> tuple[str | None, float | None]:
        best_name = None
        best_dist = math.inf
        for name, candidate in candidates.items():
            dist = self._distance(pos, candidate)
            if dist < best_dist:
                best_name = name
                best_dist = dist
        return best_name, None if best_name is None else best_dist

    def _world_translation(self, prim_path: str) -> Gf.Vec3d | None:
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()

    def _set_cube_xform(self, prim_path: str, translate, scale) -> None:
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
        xf.AddScaleOp().Set(Gf.Vec3f(*scale))

    def _author_state(self) -> None:
        root = self.stage.GetPrimAtPath(self.root_path)
        if not root:
            return
        root.CreateAttribute("dvrkLeIsaac:runtimeTaskId", Sdf.ValueTypeNames.Token).Set(self.state.task_id)
        root.CreateAttribute("dvrkLeIsaac:runtimeLabel", Sdf.ValueTypeNames.String).Set(self.state.label)
        root.CreateAttribute("dvrkLeIsaac:runtimeObjectCount", Sdf.ValueTypeNames.Int).Set(self.state.object_count)
        root.CreateAttribute("dvrkLeIsaac:runtimeHeldSides", Sdf.ValueTypeNames.StringArray).Set(self.state.held_sides)
        root.CreateAttribute("dvrkLeIsaac:runtimeHeldObjects", Sdf.ValueTypeNames.StringArray).Set(
            [f"{side}:{path}" for side, path in sorted(self.state.held_objects.items())]
        )
        root.CreateAttribute("dvrkLeIsaac:runtimeTargetHits", Sdf.ValueTypeNames.StringArray).Set(
            self.state.target_hits
        )
        root.CreateAttribute("dvrkLeIsaac:runtimeComplete", Sdf.ValueTypeNames.Bool).Set(
            bool(self.state.progress.get("complete", False))
        )
        root.CreateAttribute("dvrkLeIsaac:runtimeProgressJson", Sdf.ValueTypeNames.String).Set(
            json.dumps(self.state.progress, sort_keys=True)
        )

    def _warn_once(self, message: str) -> None:
        if message not in self.warnings:
            self.warnings.append(message)

    def _short_name(self, prim_path: str) -> str:
        return prim_path.rstrip("/").split("/")[-1]

    def _distance(self, a: Gf.Vec3d, b: Gf.Vec3d) -> float:
        return math.sqrt(sum((float(a[i]) - float(b[i])) ** 2 for i in range(3)))
