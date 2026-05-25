#!/usr/bin/env python3
"""No-hardware preflight for SO-101 dVRK limit feedback.

This opens the configured USD stage, runs the shared SO-101/PSM bidirectional
mapper against the real PSM joint limits, and simulates repeated limit feedback
updates on fake leader poses. It does not connect to hardware.

Run with Isaac Sim's Python:
  isaac-sim-python preflight_so101_limit_feedback.py
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

from so101_dvrk_bidirectional import (
    bidirectional_targets_from_so101,
    rate_limit_feedback,
)


ROOT = Path(__file__).resolve().parents[1]
SO101_AXIS_DEFAULTS = {
    "shoulder_pan": 0.0,
    "shoulder_lift": 0.0,
    "elbow_flex": 0.0,
    "wrist_flex": 0.0,
    "wrist_roll": 0.0,
    "gripper": 50.0,
}


def load_yaml(path: Path) -> dict[str, Any]:
    import yaml

    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def joint_limits(stage: Any, joint_path: str) -> tuple[float | None, float | None]:
    prim = stage.GetPrimAtPath(joint_path)
    if not prim:
        raise RuntimeError(f"missing joint prim: {joint_path}")
    values = []
    for attr_name in ("physics:lowerLimit", "physics:upperLimit"):
        attr = prim.GetAttribute(attr_name)
        value = attr.Get() if attr else None
        values.append(float(value) if value is not None and math.isfinite(float(value)) else None)
    return values[0], values[1]


def target_limit_failures(stage: Any, targets: dict[str, float], tolerance: float = 1e-6) -> list[str]:
    failures: list[str] = []
    for joint_path, target in targets.items():
        lower, upper = joint_limits(stage, joint_path)
        if lower is not None and target < lower - tolerance:
            failures.append(f"{joint_path} target {target:g} is below lower limit {lower:g}")
        if upper is not None and target > upper + tolerance:
            failures.append(f"{joint_path} target {target:g} is above upper limit {upper:g}")
    return failures


def apply_feedback(action: dict[str, float], feedback: dict[str, float]) -> None:
    for key, value in feedback.items():
        action[key.removesuffix(".pos")] = float(value)


def simulate_side(
    stage: Any,
    arm_cfg: dict[str, Any],
    start_action: dict[str, float],
    max_step: float,
    max_ticks: int,
) -> dict[str, Any]:
    action = {**SO101_AXIS_DEFAULTS, **start_action}
    trace: list[dict[str, Any]] = []
    failures: list[str] = []
    seen_feedback = False
    for tick in range(max_ticks):
        mapped = bidirectional_targets_from_so101(action, arm_cfg, stage)
        failures.extend(target_limit_failures(stage, mapped.targets))
        feedback = rate_limit_feedback(mapped.feedback, action, max_step)
        if feedback:
            seen_feedback = True
            for key, value in feedback.items():
                current = action[key.removesuffix(".pos")]
                if max_step > 0 and abs(float(value) - current) > max_step + 1e-6:
                    failures.append(f"{key} feedback step exceeded max_step: {current:g} -> {value:g}")
            apply_feedback(action, feedback)
        trace.append(
            {
                "tick": tick,
                "action": {key: round(value, 6) for key, value in action.items()},
                "feedback": {key: round(value, 6) for key, value in feedback.items()},
                "feedback_target": {key: round(value, 6) for key, value in mapped.feedback.items()},
                "limit_reasons": dict(mapped.limit_reasons),
            }
        )
        if seen_feedback and not feedback:
            return {"ok": not failures, "ticks": tick + 1, "final_action": action, "trace": trace, "failures": failures}
    if not seen_feedback:
        failures.append("out-of-range start action never produced feedback")
    else:
        failures.append(f"feedback did not settle within {max_ticks} ticks")
    return {"ok": False, "ticks": max_ticks, "final_action": action, "trace": trace, "failures": failures}


def run_limit_feedback_preflight(
    cfg: dict[str, Any],
    scene_path: Path,
    *,
    stage: Any | None = None,
    sides: tuple[str, ...] = ("left", "right"),
    max_ticks: int = 40,
) -> dict[str, Any]:
    if stage is None:
        from pxr import Usd

        stage = Usd.Stage.Open(str(scene_path))
    if stage is None:
        raise RuntimeError(f"could not open stage: {scene_path}")

    limit_cfg = cfg.get("teleoperation", {}).get("limit_feedback", {})
    max_step = float(limit_cfg.get("max_step_per_update", 12.0))
    scenarios = {
        "left_high_source_limits": ("left", {"shoulder_pan": 250.0, "wrist_roll": 250.0, "gripper": 130.0}),
        "right_low_source_limits": ("right", {"shoulder_lift": -250.0, "elbow_flex": -250.0, "gripper": -40.0}),
    }

    results: dict[str, Any] = {}
    failures: list[str] = []
    for name, (side, action) in scenarios.items():
        if side not in sides:
            continue
        result = simulate_side(stage, cfg["arms"][side], action, max_step, max_ticks)
        results[name] = {
            **result,
            "side": side,
            "trace": result["trace"][-6:],
            "full_trace_length": len(result["trace"]),
        }
        failures.extend(f"{name}: {failure}" for failure in result["failures"])

    in_range = {
        "shoulder_pan": 0.0,
        "shoulder_lift": 0.0,
        "elbow_flex": 100.0,
        "wrist_flex": 0.0,
        "wrist_roll": 0.0,
        "gripper": 50.0,
    }
    for side in sides:
        mapped = bidirectional_targets_from_so101(in_range, cfg["arms"][side], stage)
        failures.extend(f"{side}: {failure}" for failure in target_limit_failures(stage, mapped.targets))
        if mapped.feedback:
            failures.append(f"{side}: in-range action unexpectedly produced feedback: {mapped.feedback}")

    payload = {
        "ok": not failures,
        "scene": str(scene_path),
        "max_step_per_update": max_step,
        "failures": failures,
        "results": results,
    }
    return payload


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=ROOT / "configs" / "so101_dvrk_mapping.yaml")
    parser.add_argument("--max-ticks", type=int, default=40)
    parser.add_argument("--side", choices=("left", "right", "both"), default="both")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    cfg = load_yaml(args.config)
    scene_path = (args.config.parent / cfg["scene"]["usd"]).resolve()
    sides = ("left", "right") if args.side == "both" else (args.side,)
    payload = run_limit_feedback_preflight(cfg, scene_path, sides=sides, max_ticks=args.max_ticks)
    if args.json:
        print(json.dumps(payload, indent=2, sort_keys=True))
    else:
        print("SO-101 limit feedback preflight:", "ok" if payload["ok"] else "failed")
        print(json.dumps(payload, indent=2, sort_keys=True))
    return 0 if payload["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
