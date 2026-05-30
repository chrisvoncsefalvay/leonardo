# Isaac asset build plan

## Milestone 1 goal

Milestone 1 turns the pure-Python model and control contracts into an Isaac Sim asset and runtime scaffold. It must preserve the architecture from milestone 0: controllers emit intent, the model resolves robot commands and Isaac executes articulated commands.

## Asset structure

Use layered USD assets:

```text
assets/source/dvrk/
assets/leonardo/dvrk_patient_side/
  dvrk_patient_side.usd
  configurations/
    dvrk_patient_side_base.usd
    dvrk_patient_side_physics.usd
    dvrk_patient_side_robot.usd
  features/
    sensors.usd
    controllers.usd
    ros.usd
  variants/
    psm_pair_lnd.usd
    psm_pair_lnd_ecm.usd
    full_patient_side_cart.usd
```

URDF may seed naming and topology. The final dynamics must be authored deliberately in USD/PhysX.

## Required validation

Validation must check:

- articulation roots;
- joint names and logical joint vector mapping;
- drive types, limits and units;
- collider presence;
- mass and inertia presence;
- absence of visual-only robot motion;
- absence of direct controller-to-USD-drive-target runtime writes.

## Runtime boundary

The Isaac runtime accepts `RobotCommand` instances. It should translate command values into articulation actions and expose state observations. Controller adapters must remain outside this layer.

