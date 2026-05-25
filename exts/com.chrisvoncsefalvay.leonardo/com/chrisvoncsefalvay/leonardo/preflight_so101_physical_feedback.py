#!/usr/bin/env python3
"""Guarded hardware preflight for SO-101 dVRK limit feedback.

By default this script does not connect to or move hardware. It reports which
configured SO-101 ports are present and validates the current config against
the generated dVRK USD. Use --connect to read live leader positions. Use
--drive-feedback only when the leader is clear to be servo-driven back toward a
valid pose; it only writes feedback that is produced by the current live pose.
"""

from __future__ import annotations

import argparse
import json
import os
import site
import sys
import time
from pathlib import Path
from typing import Any

def _find_release_root() -> Path:
    for parent in Path(__file__).resolve().parents:
        if (parent / "configs" / "so101_dvrk_mapping.yaml").exists():
            return parent
    raise RuntimeError("Could not locate LeOnardo release root.")

ROOT = _find_release_root()
optional_lerobot_src = os.environ.get("LEONARDO_LEROBOT_SRC")
python_paths = [Path(site.getusersitepackages())]
if optional_lerobot_src:
    python_paths.insert(0, Path(optional_lerobot_src))
for path in python_paths:
    path_text = str(path)
    if path_text not in sys.path:
        sys.path.insert(0, path_text)

from preflight_so101_limit_feedback import load_yaml, run_limit_feedback_preflight
from so101_dvrk_bidirectional import (
    bidirectional_targets_from_so101,
    feedback_for_side,
    feedback_sides,
    normalize_action,
    rate_limit_feedback,
    send_teleop_feedback,
    set_teleop_torque_for_sides,
    split_raw_action,
)


def available_serial_ports() -> list[str]:
    return sorted(str(path) for pattern in ("ttyACM*", "ttyUSB*") for path in Path("/dev").glob(pattern))


def serial_links() -> dict[str, list[str]]:
    links: dict[str, list[str]] = {}
    for root in (Path("/dev/serial/by-id"), Path("/dev/serial/by-path")):
        if not root.exists():
            continue
        for link in sorted(root.iterdir()):
            if not link.is_symlink():
                continue
            target = str(link.resolve())
            links.setdefault(target, []).append(str(link))
    return links


def port_accessible(port: str) -> bool:
    return os.path.exists(port) and os.access(port, os.R_OK | os.W_OK)


def port_status(ports: dict[str, str]) -> dict[str, dict[str, Any]]:
    stable_links = serial_links()
    return {
        side: {
            "port": port,
            "present": os.path.exists(port),
            "read_write_access": port_accessible(port),
            "stable_links": stable_links.get(str(Path(port).resolve()), []),
        }
        for side, port in ports.items()
    }


def missing_ports_from_status(statuses: dict[str, dict[str, Any]]) -> dict[str, str]:
    return {
        side: status["port"]
        for side, status in statuses.items()
        if not status["present"]
    }


def inaccessible_ports_from_status(statuses: dict[str, dict[str, Any]]) -> dict[str, str]:
    return {
        side: status["port"]
        for side, status in statuses.items()
        if status["present"] and not status["read_write_access"]
    }


def recommended_config_ports_from_status(statuses: dict[str, dict[str, Any]]) -> dict[str, str]:
    return {
        side: status["stable_links"][0]
        for side, status in statuses.items()
        if status["stable_links"] and status["port"].startswith("/dev/tty")
    }


def active_sides(side: str) -> tuple[str, ...]:
    return ("left", "right") if side == "both" else (side,)


def configured_ports(cfg: dict[str, Any], sides: tuple[str, ...]) -> dict[str, str]:
    return {side: cfg["teleoperation"][f"{side}_so101"]["port"] for side in sides}


def make_teleoperator(cfg: dict[str, Any], side: str):
    if side == "both":
        from lerobot.teleoperators import make_teleoperator_from_config
        from lerobot.teleoperators.bi_so_leader import BiSOLeaderConfig
        from lerobot.teleoperators.so_leader import SO101LeaderConfig

        left = cfg["teleoperation"]["left_so101"]
        right = cfg["teleoperation"]["right_so101"]
        return make_teleoperator_from_config(
            BiSOLeaderConfig(
                left_arm_config=SO101LeaderConfig(port=left["port"], id=left["id"], use_degrees=False),
                right_arm_config=SO101LeaderConfig(port=right["port"], id=right["id"], use_degrees=False),
            )
        )

    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    tele_cfg = cfg["teleoperation"][f"{side}_so101"]
    return SO101Leader(SO101LeaderConfig(port=tele_cfg["port"], id=tele_cfg["id"], use_degrees=False))


def read_actions(teleop, side: str) -> dict[str, dict[str, float]]:
    if side == "both":
        return split_raw_action(teleop.get_action())
    return {side: normalize_action(teleop.get_action())}


def compute_feedback(
    cfg: dict[str, Any],
    stage: Any,
    actions: dict[str, dict[str, float]],
    sides: tuple[str, ...],
    max_step: float,
    prefixed: bool,
) -> tuple[dict[str, float], dict[str, float], dict[str, Any]]:
    command: dict[str, float] = {}
    target: dict[str, float] = {}
    debug: dict[str, Any] = {}
    for side in sides:
        mapping = bidirectional_targets_from_so101(actions[side], cfg["arms"][side], stage)
        side_command = rate_limit_feedback(mapping.feedback, actions[side], max_step)
        if prefixed:
            command.update(feedback_for_side(side_command, side))
            target.update(feedback_for_side(mapping.feedback, side))
        else:
            command.update(side_command)
            target.update(mapping.feedback)
        debug[side] = {
            "limited": mapping.limited,
            "limit_reasons": mapping.limit_reasons,
            "feedback": mapping.feedback,
        }
    return command, target, debug


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=ROOT / "configs" / "so101_dvrk_mapping.yaml")
    parser.add_argument("--side", choices=("left", "right", "both"), default="both")
    parser.add_argument("--connect", action="store_true", help="Connect to configured SO-101 leader hardware.")
    parser.add_argument(
        "--drive-feedback",
        action="store_true",
        help="Enable torque and send the live pose's rate-limited limit feedback to hardware.",
    )
    parser.add_argument("--settle-s", type=float, default=0.2)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    cfg = load_yaml(args.config)
    sides = active_sides(args.side)
    ports = configured_ports(cfg, sides)
    present_ports = available_serial_ports()
    ports_status = port_status(ports)
    scene_path = (args.config.parent / cfg["scene"]["usd"]).resolve()
    limit_cfg = cfg.get("teleoperation", {}).get("limit_feedback", {})
    max_step = float(limit_cfg.get("max_step_per_update", 12.0))

    payload: dict[str, Any] = {
        "ok": all(status["present"] and status["read_write_access"] for status in ports_status.values()),
        "connected": False,
        "drive_feedback_requested": args.drive_feedback,
        "side": args.side,
        "sides": list(sides),
        "configured_ports": ports,
        "configured_port_status": ports_status,
        "present_ports": present_ports,
        "missing_ports": missing_ports_from_status(ports_status),
        "inaccessible_ports": inaccessible_ports_from_status(ports_status),
        "recommended_config_ports": recommended_config_ports_from_status(ports_status),
        "scene": str(scene_path),
        "max_step_per_update": max_step,
    }

    try:
        from pxr import Usd

        stage = Usd.Stage.Open(str(scene_path))
        if stage is None:
            raise RuntimeError(f"could not open stage: {scene_path}")
        payload["mapping_preflight"] = run_limit_feedback_preflight(
            cfg,
            scene_path,
            stage=stage,
            sides=sides,
            max_ticks=int(limit_cfg.get("preflight_max_ticks", 40)),
        )
        payload["ok"] = bool(payload["ok"] and payload["mapping_preflight"]["ok"])

        if args.drive_feedback and not args.connect:
            raise RuntimeError("--drive-feedback requires --connect")
        if args.connect:
            teleop = make_teleoperator(cfg, args.side)
            teleop.connect()
            payload["connected"] = True
            try:
                actions = read_actions(teleop, args.side)
                feedback, feedback_target, debug = compute_feedback(
                    cfg,
                    stage,
                    actions,
                    sides,
                    max_step,
                    prefixed=args.side == "both",
                )
                payload.update(
                    actions=actions,
                    feedback=feedback,
                    feedback_target=feedback_target,
                    limit_debug=debug,
                    would_drive_sides=sorted(feedback_sides(feedback) or set(sides) if feedback else []),
                )
                if args.drive_feedback and feedback:
                    drive_sides = feedback_sides(feedback) or set(sides)
                    set_teleop_torque_for_sides(teleop, drive_sides, True)
                    send_teleop_feedback(teleop, feedback)
                    time.sleep(max(0.0, args.settle_s))
                    set_teleop_torque_for_sides(teleop, drive_sides, False)
                    payload["sent_feedback"] = True
                else:
                    payload["sent_feedback"] = False
            finally:
                if args.drive_feedback:
                    set_teleop_torque_for_sides(teleop, set(sides), False)
                teleop.disconnect()
                payload["connected"] = False
    except BaseException as exc:
        payload["ok"] = False
        payload["error_type"] = type(exc).__name__
        payload["error"] = str(exc)

    if args.json:
        print(json.dumps(payload, indent=2, sort_keys=True))
    else:
        print("SO-101 physical feedback preflight:", "ok" if payload["ok"] else "failed")
        print(json.dumps(payload, indent=2, sort_keys=True))
    return 0 if payload["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
