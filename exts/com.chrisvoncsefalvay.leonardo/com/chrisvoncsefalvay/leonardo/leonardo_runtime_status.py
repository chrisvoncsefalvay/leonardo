"""Compact status formatters for the LeOnardo runtime pane."""

from __future__ import annotations

import json
from typing import Any


def _json(payload: dict[str, Any]) -> str:
    return json.dumps(payload, sort_keys=True, separators=(",", ":"))


def _event_reasons(event_debug: Any) -> dict[str, str]:
    if not isinstance(event_debug, dict):
        return {}
    reasons: dict[str, str] = {}
    for name, event in event_debug.items():
        if isinstance(event, dict) and event.get("reason"):
            reasons[str(name)] = str(event["reason"])
    return reasons


def _nearest_deformable_distance(samples: Any) -> float | None:
    if not isinstance(samples, list):
        return None
    distances = [
        float(sample["nearest_distance_m"])
        for sample in samples
        if isinstance(sample, dict) and sample.get("nearest_distance_m") is not None
    ]
    if not distances:
        return None
    return round(min(distances), 5)


def format_suture_runtime_status(status: dict[str, Any]) -> str:
    """Return a compact stitch/pull/deformable/contact summary for the pane."""
    payload: dict[str, Any] = {}

    stitch = status.get("last_stitch")
    if isinstance(stitch, dict) and stitch:
        payload["stitch"] = {
            "insertion": bool(stitch.get("insertion_punctured", False)),
            "exit": bool(stitch.get("exit_punctured", False)),
            "thread": bool(stitch.get("thread_anchored_to_tissue", False)),
            "attachments": len(stitch.get("active_attachments") or []),
        }
        reasons = _event_reasons(stitch.get("event_debug"))
        if reasons:
            payload["stitch"]["reasons"] = reasons
        if stitch.get("warnings"):
            payload["stitch"]["warnings"] = len(stitch.get("warnings") or [])

    pull = status.get("last_pull_through")
    if isinstance(pull, dict) and pull:
        event = pull.get("event_debug") if isinstance(pull.get("event_debug"), dict) else {}
        payload["pull"] = {
            "complete": bool(pull.get("pull_through_complete", False)),
            "ready": bool(pull.get("ready_for_knot", False)),
            "distance": pull.get("pull_distance_m"),
            "lateral": pull.get("lateral_error_m"),
            "reason": event.get("reason"),
        }
        if pull.get("warnings"):
            payload["pull"]["warnings"] = len(pull.get("warnings") or [])

    deformable = status.get("last_deformable")
    if isinstance(deformable, dict) and deformable:
        samples = deformable.get("samples")
        payload["deformable"] = {
            "active": deformable.get("active_pairs", []),
            "samples": len(samples or []),
            "nearest": _nearest_deformable_distance(samples),
        }
        if deformable.get("warnings"):
            payload["deformable"]["warnings"] = len(deformable.get("warnings") or [])

    contact = status.get("last_contact")
    if isinstance(contact, dict) and contact:
        payload["contact"] = {
            "prepared": bool(contact.get("prepared", False)),
            "subscribed": bool(contact.get("subscribed", False)),
            "needle_tissue": bool(contact.get("needle_tissue_contact", False)),
            "events": int(contact.get("contact_event_count", 0) or 0),
            "active": contact.get("active_pairs", []),
        }
        if contact.get("warnings"):
            payload["contact"]["warnings"] = len(contact.get("warnings") or [])

    return "-" if not payload else _json(payload)
