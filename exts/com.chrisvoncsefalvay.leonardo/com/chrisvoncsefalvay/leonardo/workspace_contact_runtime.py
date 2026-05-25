"""Runtime contact probe for hard workspace boundaries.

This watches the PSM rigid bodies against fixed workspace geometry such as the
ground plane and training props. The bridge uses the active side signal to hold
the last safe PSM target and send a small recoil command back to the SO-101.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any

from pxr import Sdf, Usd


@dataclass
class WorkspaceContactEvent:
    event_type: str
    side: str
    collider0: str
    collider1: str


@dataclass
class WorkspaceContactState:
    enabled: bool
    prepared: bool
    subscribed: bool
    active_sides: list[str] = field(default_factory=list)
    report_actors: list[str] = field(default_factory=list)
    prepared_actors: list[str] = field(default_factory=list)
    protected_roots: list[str] = field(default_factory=list)
    contact_event_count: int = 0
    recent_events: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class WorkspaceContactRuntime:
    """Collect PSM-to-workspace contact reports."""

    def __init__(self, stage: Usd.Stage, cfg: dict[str, Any], active_sides: tuple[str, ...] | set[str]):
        self.stage = stage
        self.cfg = cfg
        feedback_cfg = cfg.get("teleoperation", {}).get("workspace_contact_feedback", {})
        self.enabled = bool(feedback_cfg.get("enabled", True))
        self.report_threshold = float(feedback_cfg.get("report_threshold", 0.0))
        self.max_events = int(feedback_cfg.get("max_events", 128))
        self.hold_ticks = max(1, int(feedback_cfg.get("hold_ticks", 12)))
        self.robot_roots = self._robot_roots(tuple(active_sides))
        self.protected_roots = self._protected_roots()
        self.report_actors = self._report_actors()
        self.prepared_actors: list[str] = []
        self.events: list[WorkspaceContactEvent] = []
        self.warnings: list[str] = []
        self._active_ticks: dict[str, int] = {}
        self._subscription = None
        self._started = False
        self.state = self._make_state()

    def prepare_contact_reports(self) -> WorkspaceContactState:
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
                self._warn_once(f"missing workspace contact actor: {actor}")
                continue
            api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
            api.CreateThresholdAttr().Set(self.report_threshold)
            if actor not in self.prepared_actors:
                self.prepared_actors.append(actor)
        self.state = self._make_state()
        self._author_state()
        return self.state

    def start(self) -> WorkspaceContactState:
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
                self._warn_once(f"could not subscribe to workspace contact reports: {exc}")
        self.state = self._make_state()
        self._author_state()
        return self.state

    def stop(self) -> None:
        self._subscription = None
        self._started = False
        self.state = self._make_state()
        self._author_state()

    def update(self) -> WorkspaceContactState:
        active_sides = [side for side, ticks in self._active_ticks.items() if ticks > 0]
        for side in active_sides:
            self._active_ticks[side] = max(0, self._active_ticks[side] - 1)
        self.state = self._make_state(active_sides=sorted(active_sides))
        self._author_state()
        return self.state

    def _on_contact_event(self, contact_headers, _contact_data, _friction_anchors) -> None:
        from omni.physics.core import ContactEventType
        from pxr import PhysicsSchemaTools

        for header in contact_headers:
            event_type = self._contact_type_name(header.type, ContactEventType)
            collider0 = str(PhysicsSchemaTools.intToSdfPath(header.collider0))
            collider1 = str(PhysicsSchemaTools.intToSdfPath(header.collider1))
            side = self._matched_side(collider0, collider1)
            if side is None:
                continue
            if event_type == "lost":
                self._active_ticks[side] = 0
            else:
                self._active_ticks[side] = self.hold_ticks
            self.events.append(
                WorkspaceContactEvent(
                    event_type=event_type,
                    side=side,
                    collider0=collider0,
                    collider1=collider1,
                )
            )
            if len(self.events) > self.max_events:
                self.events = self.events[-self.max_events :]

    def _robot_roots(self, active_sides: tuple[str, ...]) -> dict[str, str]:
        robots = self.cfg.get("scene", {}).get("robots", {})
        roots: dict[str, str] = {}
        for side in active_sides:
            root = robots.get(side, {}).get("prim")
            if root:
                roots[side] = str(root)
        return roots

    def _protected_roots(self) -> list[str]:
        roots: list[str] = []
        ground = self.cfg.get("scene", {}).get("task_assets", {}).get("ground_plane")
        if ground:
            roots.append(str(ground))
        task_root_path = str(self.cfg.get("_active_task_scene", {}).get("task_root", "/World/Task/TrainingObjects"))
        task_root = self.stage.GetPrimAtPath(task_root_path)
        if task_root:
            for prim in Usd.PrimRange(task_root):
                fixed = prim.GetAttribute("dvrkLeIsaac:fixedTrainingProp")
                if fixed and fixed.Get():
                    roots.append(str(prim.GetPath()))
        return sorted(set(roots))

    def _report_actors(self) -> list[str]:
        actors: set[str] = set(self.protected_roots)
        for root_path in self.robot_roots.values():
            root = self.stage.GetPrimAtPath(root_path)
            if not root:
                continue
            for prim in Usd.PrimRange(root):
                if "PhysicsRigidBodyAPI" in prim.GetAppliedSchemas():
                    actors.add(str(prim.GetPath()))
        return sorted(actors)

    def _matched_side(self, collider0: str, collider1: str) -> str | None:
        for side, robot_root in self.robot_roots.items():
            robot_hit = self._path_matches(collider0, robot_root) or self._path_matches(collider1, robot_root)
            workspace_hit = any(
                self._path_matches(collider0, root) or self._path_matches(collider1, root)
                for root in self.protected_roots
            )
            if robot_hit and workspace_hit:
                return side
        return None

    def _make_state(self, *, active_sides: list[str] | None = None) -> WorkspaceContactState:
        if active_sides is None:
            active_sides = sorted(side for side, ticks in self._active_ticks.items() if ticks > 0)
        return WorkspaceContactState(
            enabled=self.enabled,
            prepared=bool(self.prepared_actors),
            subscribed=self._started and self._subscription is not None,
            active_sides=list(active_sides),
            report_actors=list(self.report_actors),
            prepared_actors=list(self.prepared_actors),
            protected_roots=list(self.protected_roots),
            contact_event_count=len(self.events),
            recent_events=[asdict(event) for event in self.events[-10:]],
            warnings=list(self.warnings),
        )

    def _author_state(self) -> None:
        target = self.stage.GetPrimAtPath("/World/Task/SutureWorkflow") or self.stage.GetPrimAtPath(
            "/World/Task/TrainingObjects"
        )
        if not target:
            return
        target.CreateAttribute("dvrkLeIsaac:workspaceContactEnabled", Sdf.ValueTypeNames.Bool).Set(
            self.state.enabled
        )
        target.CreateAttribute("dvrkLeIsaac:workspaceContactPrepared", Sdf.ValueTypeNames.Bool).Set(
            self.state.prepared
        )
        target.CreateAttribute("dvrkLeIsaac:workspaceContactSubscribed", Sdf.ValueTypeNames.Bool).Set(
            self.state.subscribed
        )
        target.CreateAttribute("dvrkLeIsaac:workspaceContactActiveSides", Sdf.ValueTypeNames.StringArray).Set(
            self.state.active_sides
        )
        target.CreateAttribute("dvrkLeIsaac:workspaceContactEventCount", Sdf.ValueTypeNames.Int).Set(
            self.state.contact_event_count
        )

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
