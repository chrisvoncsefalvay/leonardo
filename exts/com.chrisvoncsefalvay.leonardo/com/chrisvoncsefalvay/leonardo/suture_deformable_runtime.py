"""Deformable phantom proximity probe for suturing.

PhysX rigid contact reports do not currently emit useful needle-to-phantom
events for the challenge deformable asset. This runtime reads the deformable
body collision/simulation points and exposes a contact-like proximity signal
for insertion and exit stitch gates.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

from pxr import Gf, Sdf, Usd, UsdGeom


@dataclass
class DeformableProbeSample:
    name: str
    needle_actor: str
    tissue_actor: str
    marker_path: str | None
    source_attr: str | None
    point_count: int
    nearest_distance_m: float | None
    nearest_point: tuple[float, float, float] | None
    needle_position: tuple[float, float, float] | None
    needle_marker_lateral_m: float | None
    surface_gap_m: float | None
    contact_like: bool


@dataclass
class SutureDeformableState:
    enabled: bool
    contact_threshold_m: float
    lateral_threshold_m: float
    active_pairs: list[str] = field(default_factory=list)
    samples: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class SutureDeformableRuntime:
    """Monitor needle proximity to deformable phantom collision points."""

    def __init__(self, stage: Usd.Stage, cfg: dict[str, Any]):
        self.stage = stage
        self.cfg = cfg
        suture_cfg = cfg.get("suture_task", {})
        deformable_cfg = suture_cfg.get("deformable_runtime", {})
        stitch_cfg = suture_cfg.get("stitch_runtime", {})
        self.enabled = bool(deformable_cfg.get("enabled", False))
        self.contact_threshold_m = float(deformable_cfg.get("contact_threshold_m", 0.018))
        self.lateral_threshold_m = float(deformable_cfg.get("lateral_threshold_m", 0.02))
        self.sample_stride = max(1, int(deformable_cfg.get("sample_stride", 1)))
        self.surface_reference = deformable_cfg.get(
            "surface_reference", stitch_cfg.get("surface_reference", "/World/Task/Phantom")
        )
        self.default_needle = (
            deformable_cfg.get("needle_actor")
            or stitch_cfg.get("needle_body")
            or self._find_primary_needle_body()
        )
        default_pairs = {
            name: {
                "needle_actor": self.default_needle,
                "tissue_actor": actor,
                "marker": suture_cfg.get("goal_markers", {}).get(name),
            }
            for name, actor in stitch_cfg.get("tissue_actors", {}).items()
        }
        configured_pairs = deformable_cfg.get("pairs", {})
        self.pairs: dict[str, dict[str, str | None]] = {
            name: dict(pair) for name, pair in {**default_pairs, **configured_pairs}.items()
        }
        self.warnings: list[str] = []
        self.state = self._make_state([])
        self._author_state()

    def update(self) -> SutureDeformableState:
        if not self.enabled:
            self.state = self._make_state([])
            self._author_state()
            return self.state
        samples = [sample for sample in (self._sample_pair(name, pair) for name, pair in self.pairs.items()) if sample]
        self.state = self._make_state(samples)
        self._author_state()
        return self.state

    def sample_for(self, name: str, state: SutureDeformableState | dict[str, Any] | None = None) -> dict[str, Any] | None:
        payload = self.state.to_dict() if state is None else self._state_payload(state)
        for sample in payload.get("samples", []):
            if sample.get("name") == name:
                return sample
        return None

    def _sample_pair(self, name: str, pair: dict[str, str | None]) -> DeformableProbeSample | None:
        needle_actor = pair.get("needle_actor") or self.default_needle
        tissue_actor = pair.get("tissue_actor")
        marker_path = pair.get("marker")
        if not needle_actor or not tissue_actor:
            self._warn_once(f"deformable pair {name} is missing needle or tissue actor")
            return None
        needle_pos = self._world_translation(needle_actor)
        if needle_pos is None:
            self._warn_once(f"missing deformable probe needle actor: {needle_actor}")
            return None
        tissue_prim = self.stage.GetPrimAtPath(tissue_actor)
        if not tissue_prim:
            self._warn_once(f"missing deformable probe tissue actor: {tissue_actor}")
            return None
        source_attr, points = self._deformable_points(tissue_prim)
        if not points:
            self._warn_once(f"deformable probe tissue actor has no point data: {tissue_actor}")
            return None

        tissue_world = UsdGeom.Xformable(tissue_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        nearest_distance = math.inf
        nearest_point: Gf.Vec3d | None = None
        for index in range(0, len(points), self.sample_stride):
            p = points[index]
            world_point = tissue_world.Transform(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2])))
            distance = self._distance(needle_pos, world_point)
            if distance < nearest_distance:
                nearest_distance = distance
                nearest_point = world_point

        marker_pos = self._world_translation(marker_path) if marker_path else None
        needle_marker_lateral = self._lateral_distance(needle_pos, marker_pos) if marker_pos is not None else None
        surface_top = self._bbox_top(self.surface_reference)
        surface_gap = None if surface_top is None else float(needle_pos[2]) - surface_top
        contact_like = nearest_distance <= self.contact_threshold_m and (
            needle_marker_lateral is None or needle_marker_lateral <= self.lateral_threshold_m
        )
        return DeformableProbeSample(
            name=name,
            needle_actor=str(needle_actor),
            tissue_actor=str(tissue_actor),
            marker_path=str(marker_path) if marker_path else None,
            source_attr=source_attr,
            point_count=len(points),
            nearest_distance_m=self._round(nearest_distance),
            nearest_point=self._round_vec(nearest_point),
            needle_position=self._round_vec(needle_pos),
            needle_marker_lateral_m=self._round(needle_marker_lateral),
            surface_gap_m=self._round(surface_gap),
            contact_like=bool(contact_like),
        )

    def _make_state(self, samples: list[DeformableProbeSample]) -> SutureDeformableState:
        active_pairs = sorted(sample.name for sample in samples if sample.contact_like)
        return SutureDeformableState(
            enabled=self.enabled,
            contact_threshold_m=self.contact_threshold_m,
            lateral_threshold_m=self.lateral_threshold_m,
            active_pairs=active_pairs,
            samples=[asdict(sample) for sample in samples],
            warnings=list(self.warnings),
        )

    def _author_state(self) -> None:
        workflow = self.stage.GetPrimAtPath("/World/Task/SutureWorkflow")
        if not workflow:
            return
        workflow.CreateAttribute("dvrkLeIsaac:deformableProbeEnabled", Sdf.ValueTypeNames.Bool).Set(
            self.state.enabled
        )
        workflow.CreateAttribute("dvrkLeIsaac:deformableContactLike", Sdf.ValueTypeNames.Bool).Set(
            bool(self.state.active_pairs)
        )
        workflow.CreateAttribute("dvrkLeIsaac:activeDeformablePairs", Sdf.ValueTypeNames.StringArray).Set(
            self.state.active_pairs
        )

    def _deformable_points(self, prim: Usd.Prim):
        for attr_name in (
            "physxDeformable:collisionPoints",
            "physxDeformable:simulationPoints",
            "physxDeformable:collisionRestPoints",
            "physxDeformable:simulationRestPoints",
        ):
            attr = prim.GetAttribute(attr_name)
            points = attr.Get() if attr else None
            if points:
                return attr_name, points
        return None, []

    def _find_primary_needle_body(self) -> str | None:
        roots = self.cfg.get("suture_task", {}).get("runtime_grasp", {}).get("needle_roots", ["/World/Task/NeedleThread"])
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
        if not prim_path:
            return None
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()

    def _bbox_top(self, prim_path: str | None) -> float | None:
        if not prim_path:
            return None
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
            useExtentsHint=True,
        )
        return float(cache.ComputeWorldBound(prim).ComputeAlignedBox().GetMax()[2])

    def _state_payload(self, state: SutureDeformableState | dict[str, Any]) -> dict[str, Any]:
        return state.to_dict() if hasattr(state, "to_dict") else dict(state)

    def _distance(self, a: Gf.Vec3d, b: Gf.Vec3d) -> float:
        return math.sqrt(sum((float(a[i]) - float(b[i])) ** 2 for i in range(3)))

    def _lateral_distance(self, a: Gf.Vec3d, b: Gf.Vec3d) -> float:
        return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))

    def _round(self, value: float | None) -> float | None:
        if value is None:
            return None
        return round(float(value), 6)

    def _round_vec(self, value: Gf.Vec3d | None) -> tuple[float, float, float] | None:
        if value is None:
            return None
        return tuple(round(float(value[i]), 6) for i in range(3))

    def _warn_once(self, message: str) -> None:
        if message not in self.warnings:
            self.warnings.append(message)
