# LeOnardo

LeOnardo is a dVRK patient-side digital twin and controller abstraction runtime for Isaac Sim.

This repository is being rebuilt from a clean slate. The current milestone establishes the package skeleton, pure-Python kinematic and control contracts, controller adapter interfaces, initial documentation and tests that run without Isaac Sim installed.

LeOnardo is not an SO-101 bridge. SO-101 leaders may become one supported controller adapter, but they are not the canonical control model.

## Current milestone

Milestone 0 provides:

- Python 3.11+ package layout under `src/leonardo`.
- Pure-Python transform, DH, PSM, ECM, SUJ and instrument scaffolding.
- Canonical `ControlIntent` and `RobotCommand` contracts.
- Deterministic keyboard/mouse controller adapter scaffolding.
- Isaac Sim integration stubs under `src/leonardo/sim/isaac`.
- Tests for pure-Python model, control and controller code.

Isaac asset generation, validation and runtime articulation control are scheduled for milestone 1.

## Architecture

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

Controllers emit intent. The robot model resolves that intent into robot commands. Isaac Sim executes articulated robot commands. No controller directly mutates USD joint drive targets.

## Install

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -e .[dev]
```

Optional SciPy support:

```powershell
python -m pip install -e .[dev,scipy]
```

## Test

```powershell
python -m pytest
```

If ruff is installed:

```powershell
python -m ruff check .
```

## Status

This is research and simulation software. It is not a medical device, surgical trainer, clinical planning tool or clinical decision support system.

