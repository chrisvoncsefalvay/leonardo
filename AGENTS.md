## Project identity

This repository is LeOnardo: a principled Isaac Sim dVRK patient-side simulator and controller abstraction layer.

LeOnardo is not an SO-101 bridge. LeOnardo is not a demo script. LeOnardo is not a pile of transforms in a trench coat.

The robot model has authority. Controllers emit intent. The simulator executes physically valid robot commands.

## Non-negotiable architectural rules

1. Do not couple any input device directly to the robot model.
2. Do not make SO-101 the canonical control space.
3. Do not write controller code that directly mutates USD joint target attributes.
4. Do not encode dVRK kinematics inside UI code.
5. Do not encode Isaac Sim implementation details inside controller adapters.
6. Do not add task/runtime logic that depends on a specific controller.
7. Do not create fake visual-only robot behaviour and call it simulation.
8. Do not use magic transforms when a joint, constraint, articulation or transmission is the correct model.
9. Do not add unmodelled instruments behind a UI selector.
10. Do not hide unit conversions. Every radian/degree/metre convention must be explicit and tested.

## Preferred architecture

The control path is:

```text
controller source
-> controller adapter
-> canonical ControlIntent
-> command resolver
-> dVRK patient-side kinematic/dynamic model
-> Isaac articulation command
-> physically authored USD/PhysX robot
```

## Main packages

Use this structure unless there is a strong reason to improve it:

```text
src/leonardo/
  model/
  control/
  controllers/
  sim/isaac/
  lab/
  ext/

tests/
  model/
  control/
  controllers/
  sim/

docs/
  images/

assets/
  source/
  leonardo/

configs/
  robots/
  controllers/
  scenes/
```

## Coding standards

Use Python 3.11+.

Use:

- dataclasses or pydantic-style typed structures for core model/config objects;
- numpy for matrix math;
- scipy only if needed and declared;
- pytest for tests;
- ruff for linting;
- mypy or pyright-compatible annotations.

Avoid:

- global mutable runtime state;
- implicit singleton stages;
- hidden Isaac imports in pure model code;
- controller-specific names in robot model code;
- untested sign conventions;
- untested matrix multiplication order.

Pure model code must be importable without Isaac Sim installed.

Isaac-specific imports must live under:

```text
src/leonardo/sim/isaac/
src/leonardo/ext/
```

## Testing expectations

Always add tests for:

- frame transforms;
- DH/FK calculations;
- PSM joint vector conventions;
- ECM joint vector conventions;
- SUJ transform composition;
- Large Needle Driver coupling/transmission math;
- joint limits;
- controller-to-ControlIntent conversion;
- ControlIntent-to-RobotCommand resolution;
- unit conversions;
- shape and dtype of public APIs.

The minimum local check command is:

```powershell
python -m pytest
```

If ruff is configured:

```powershell
python -m ruff check .
```

If mypy/pyright is configured:

```powershell
python -m mypy src tests
```

## Documentation expectations

The first major documentation artifact is:

```text
docs/dvrk-patient-side-kinematics-and-control.md
```

It must explain:

- PSM kinematic chain;
- ECM kinematic chain;
- SUJ role and setup transform chain;
- 8 mm Large Needle Driver instrument model;
- joint coordinates and frames;
- remote centre of motion;
- DH parameters and transform order;
- coupling/transmission math;
- limits and safety assumptions;
- how this maps into Isaac Sim articulation assets.

Documentation must include diagrams. If diagrams are generated from text, keep the source files in `docs/images/src/` or `docs/generated/`.

## First supported instrument

Only implement the 8 mm Large Needle Driver initially.

Do not add UI entries or config entries for Maryland Bipolar, Cadiere Forceps, scissors or custom tools until their kinematics/transmission model is implemented and tested.

## Canonical joint vectors

PSM logical joint vector:

```text
q_psm = [
  outer_yaw,
  outer_pitch,
  insertion,
  tool_roll,
  wrist_pitch,
  wrist_yaw,
  jaw
]
```

ECM logical joint vector:

```text
q_ecm = [
  outer_yaw,
  outer_pitch,
  insertion,
  roll
]
```

SUJ state is not teleoperation motion. Treat SUJ as patient-side setup state:

```text
T_world_cart
T_cart_suj_arm_i(q_suj_i)
T_suj_arm_i_active_arm_base
brake_state_i
```

## ControlIntent contract

Controllers emit `ControlIntent`. They do not command Isaac directly.

## RobotCommand contract

`RobotCommand` is the output of the resolver. It contains explicit target robot, command mode, joint names, values, units, frame metadata, safety status and optional diagnostic notes.

## Isaac Sim expectations

Isaac Sim implementation must use an articulation-centric design.

The Isaac layer should:

- load or build USD robot assets;
- apply physics schemas;
- configure joints, drives, limits, masses, inertias and colliders;
- apply ArticulationAction-style commands;
- run asset validation;
- expose state observations.

Do not use direct USD drive target mutation as the main runtime control path.

## Asset expectations

Use layered USD asset structure:

```text
assets/source/dvrk/
assets/leonardo/dvrk_patient_side/
  dvrk_patient_side.usd
  configurations/
  features/
  variants/
```

URDF may seed structure and naming, but the Isaac dynamics must be authored deliberately.

## Controller priority

Implement controllers in this order:

1. keyboard/mouse, because it is deterministic and testable;
2. SpaceMouse;
3. SO-101 remapping;
4. XR;
5. learned policy / external clients.

SO-101 must be just another adapter.

## Tone

Prefer precise, boring correctness over demo magic. The robot should be right before it is impressive.

