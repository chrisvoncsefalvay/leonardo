"""Runtime PhysX contact probe for the dVRK suturing scene.

The stitch runtime currently uses a puncture-window heuristic. This helper
prepares Isaac contact reports for the needle and deformable phantom actors,
subscribes to physics contact events when Kit is running, and exposes filtered
needle-to-tissue contact telemetry that can replace the heuristic once the
direct task is stable.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any

from pxr import Sdf, Usd


@dataclass
class SutureContactEvent:
    event_type: str
    collider0: str
    collider1: str
    matched_pairs: list[str] = field(default_factory=list)


@dataclass
class SutureContactState:
    enabled: bool
    prepared: bool
    subscribed: bool
    report_actors: list[str] = field(default_factory=list)
    prepared_actors: list[str] = field(default_factory=list)
    monitored_pairs: dict[str, dict[str, str]] = field(default_factory=dict)
    contact_event_count: int = 0
    needle_tissue_contact: bool = False
    active_pairs: list[str] = field(default_factory=list)
    recent_events: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class SutureContactRuntime:
    """Collect PhysX contact reports for needle/tissue interaction."""

    def __init__(self, stage: Usd.Stage, cfg: dict[str, Any]):
        self.stage = stage
        suture_cfg = cfg.get("suture_task", {})
        contact_cfg = suture_cfg.get("contact_runtime", {})
        stitch_cfg = suture_cfg.get("stitch_runtime", {})
        self.enabled = bool(contact_cfg.get("enabled", False))
        self.report_threshold = float(contact_cfg.get("report_threshold", 0.0))
        self.max_events = int(contact_cfg.get("max_events", 128))
        default_needle = (
            contact_cfg.get("needle_actor")
            or stitch_cfg.get("needle_body")
            or self._find_primary_needle_body(cfg)
        )
        default_pairs = {
            name: {"needle_actor": default_needle, "tissue_actor": actor}
            for name, actor in stitch_cfg.get("tissue_actors", {}).items()
        }
        self.monitored_pairs: dict[str, dict[str, str]] = {
            name: dict(pair) for name, pair in {**default_pairs, **contact_cfg.get("monitor_pairs", {})}.items()
        }
        report_actors = list(contact_cfg.get("report_actors", []))
        if default_needle:
            report_actors.append(default_needle)
        for pair in self.monitored_pairs.values():
            report_actors.extend(path for path in pair.values() if path)
        self.report_actors = sorted(set(report_actors))
        self.prepared_actors: list[str] = []
        self.events: list[SutureContactEvent] = []
        self.warnings: list[str] = []
        self._subscription = None
        self._started = False
        self.state = self._make_state()

    def prepare_contact_reports(self) -> SutureContactState:
        if not self.enabled:
            self.state = self._make_state()
            self._author_state()
            return self.state
        try:
            from pxr import PhysxSchema
        except ImportError as exc:
            self._warn_once(f"PhysxSchema is unavailable until Kit loads physics schemas: {exc}")
            self.state = self._make_state()
            self._author_state()
            return self.state

        for actor in self.report_actors:
            prim = self.stage.GetPrimAtPath(actor)
            if not prim:
                self._warn_once(f"missing contact report actor: {actor}")
                continue
            api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
            api.CreateThresholdAttr().Set(self.report_threshold)
            if actor not in self.prepared_actors:
                self.prepared_actors.append(actor)
        self.state = self._make_state()
        self._author_state()
        return self.state

    def start(self) -> SutureContactState:
        if not self.enabled:
            return self._make_state()
        self.prepare_contact_reports()
        if self._subscription is None:
            try:
                from omni.physics.core import get_physics_simulation_interface

                self._subscription = get_physics_simulation_interface().subscribe_physics_contact_report_events(
                    self._on_contact_event
                )
                self._started = True
            except Exception as exc:  # pragma: no cover - exercised only inside Kit
                self._warn_once(f"could not subscribe to physics contact reports: {exc}")
        self.state = self._make_state()
        self._author_state()
        return self.state

    def stop(self) -> None:
        self._subscription = None
        self._started = False
        self.state = self._make_state()
        self._author_state()

    def update(self) -> SutureContactState:
        self.state = self._make_state()
        self._author_state()
        return self.state

    def clear(self) -> None:
        self.events = []
        self.state = self._make_state()
        self._author_state()

    def _on_contact_event(self, contact_headers, _contact_data, _friction_anchors) -> None:
        from omni.physics.core import ContactEventType
        from pxr import PhysicsSchemaTools

        for header in contact_headers:
            event_type = self._contact_type_name(header.type, ContactEventType)
            collider0 = str(PhysicsSchemaTools.intToSdfPath(header.collider0))
            collider1 = str(PhysicsSchemaTools.intToSdfPath(header.collider1))
            matched_pairs = self._matched_pairs(collider0, collider1)
            if not matched_pairs:
                continue
            self.events.append(
                SutureContactEvent(
                    event_type=event_type,
                    collider0=collider0,
                    collider1=collider1,
                    matched_pairs=matched_pairs,
                )
            )
            if len(self.events) > self.max_events:
                self.events = self.events[-self.max_events :]

    def _matched_pairs(self, collider0: str, collider1: str) -> list[str]:
        matched: list[str] = []
        for name, pair in self.monitored_pairs.items():
            needle = pair.get("needle_actor")
            tissue = pair.get("tissue_actor")
            if not needle or not tissue:
                continue
            needle_hit = self._path_matches(collider0, needle) or self._path_matches(collider1, needle)
            tissue_hit = self._path_matches(collider0, tissue) or self._path_matches(collider1, tissue)
            if needle_hit and tissue_hit:
                matched.append(name)
        return matched

    def _make_state(self) -> SutureContactState:
        active_pairs = sorted({pair for event in self.events for pair in event.matched_pairs})
        return SutureContactState(
            enabled=self.enabled,
            prepared=bool(self.prepared_actors),
            subscribed=self._started and self._subscription is not None,
            report_actors=list(self.report_actors),
            prepared_actors=list(self.prepared_actors),
            monitored_pairs={name: dict(pair) for name, pair in self.monitored_pairs.items()},
            contact_event_count=len(self.events),
            needle_tissue_contact=bool(active_pairs),
            active_pairs=active_pairs,
            recent_events=[asdict(event) for event in self.events[-10:]],
            warnings=list(self.warnings),
        )

    def _author_state(self) -> None:
        workflow = self.stage.GetPrimAtPath("/World/Task/SutureWorkflow")
        if not workflow:
            return
        workflow.CreateAttribute("dvrkLeIsaac:contactProbeEnabled", Sdf.ValueTypeNames.Bool).Set(self.state.enabled)
        workflow.CreateAttribute("dvrkLeIsaac:contactProbePrepared", Sdf.ValueTypeNames.Bool).Set(
            self.state.prepared
        )
        workflow.CreateAttribute("dvrkLeIsaac:contactProbeSubscribed", Sdf.ValueTypeNames.Bool).Set(
            self.state.subscribed
        )
        workflow.CreateAttribute("dvrkLeIsaac:needleTissueContact", Sdf.ValueTypeNames.Bool).Set(
            self.state.needle_tissue_contact
        )
        workflow.CreateAttribute("dvrkLeIsaac:contactEventCount", Sdf.ValueTypeNames.Int).Set(
            self.state.contact_event_count
        )
        workflow.CreateAttribute("dvrkLeIsaac:activeContactPairs", Sdf.ValueTypeNames.StringArray).Set(
            self.state.active_pairs
        )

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

    def _contact_type_name(self, value: Any, contact_event_type: Any) -> str:
        names = {
            getattr(contact_event_type, "CONTACT_FOUND", object()): "found",
            getattr(contact_event_type, "CONTACT_PERSISTS", object()): "persists",
            getattr(contact_event_type, "CONTACT_LOST", object()): "lost",
        }
        return names.get(value, str(value))

    def _path_matches(self, collider: str, root: str) -> bool:
        return collider == root or collider.startswith(root + "/") or root.startswith(collider + "/")

    def _warn_once(self, message: str) -> None:
        if message not in self.warnings:
            self.warnings.append(message)
