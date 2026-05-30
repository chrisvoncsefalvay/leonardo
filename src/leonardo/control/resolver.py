"""Control intent to robot command resolver."""

from __future__ import annotations

from dataclasses import dataclass, field

from leonardo.control.commands import RobotCommand, SafetyStatus, infer_joint_unit
from leonardo.control.intents import ControlIntent, ControlMode
from leonardo.control.safety import AllowAllSafetyHook, SafetyHook
from leonardo.control.scaling import apply_scale


@dataclass
class CommandResolver:
    """Milestone 0 resolver.

    Only joint-position intents are resolved. Other modes require explicit
    kinematic or runtime support in later milestones.
    """

    safety_hook: SafetyHook = field(default_factory=AllowAllSafetyHook)

    def resolve(self, intent: ControlIntent) -> RobotCommand | None:
        if intent.clutch:
            return None
        if intent.mode is not ControlMode.JOINT_POSITION:
            raise NotImplementedError(f"mode not resolved in milestone 0: {intent.mode.value}")

        scaled_values = apply_scale(intent.values, intent.scale)
        joint_names = tuple(scaled_values.keys())
        values = tuple(scaled_values[name] for name in joint_names)
        units = {name: infer_joint_unit(name) for name in joint_names}
        command = RobotCommand(
            target=intent.target,
            mode=intent.mode,
            joint_names=joint_names,
            values=values,
            units=units,
            frame=intent.frame,
            source_id=intent.source_id,
            timestamp_s=intent.timestamp_s,
        )
        safety = self.safety_hook.check(command)
        if safety.allowed:
            return command
        return RobotCommand(
            target=command.target,
            mode=command.mode,
            joint_names=command.joint_names,
            values=command.values,
            units=command.units,
            frame=command.frame,
            source_id=command.source_id,
            timestamp_s=command.timestamp_s,
            safety_status=SafetyStatus.BLOCKED,
            notes=(safety.reason,),
        )

