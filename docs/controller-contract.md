# Controller contract

## Principle

Controllers are adapters. They read an external source and emit a `ControlIntent`. They do not import Isaac Sim, mutate USD attributes or encode dVRK kinematics.

## ControlIntent

`ControlIntent` is a frozen dataclass with:

- `source_id`: stable identifier for the controller instance.
- `target`: `PSM1`, `PSM2`, `ECM` or `SUJ`.
- `mode`: joint, Cartesian, camera or setup intent mode.
- `frame`: frame name for the values.
- `values`: named scalar values.
- `buttons`: active abstract buttons.
- `clutch`: whether motion should be suppressed or re-referenced by downstream logic.
- `scale`: explicit input scale.
- `timestamp_s`: source timestamp in seconds.

Controllers may produce sparse values. A keyboard adapter can emit a joint velocity for one axis; a SpaceMouse can emit a Cartesian twist; an external policy can emit joint positions. The resolver decides what is supported for the target robot.

## RobotCommand

`RobotCommand` is resolver output. It contains:

- target robot;
- command mode;
- ordered joint names;
- ordered scalar values;
- per-joint units;
- frame metadata;
- safety status;
- source and timestamp;
- optional diagnostic notes.

Milestone 0 implements only basic joint-position resolution. It intentionally does not fake IK for Cartesian modes.

## Unsupported modes

Unsupported modes should fail loudly. A controller adapter may emit a valid `ControlIntent` that the current resolver cannot yet execute. That is preferable to hiding unsupported behaviour behind visual-only motion.

