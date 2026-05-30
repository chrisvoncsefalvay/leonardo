# dVRK patient-side kinematics and control

## Purpose

LeOnardo models the dVRK patient-side system as a robot first and a controller target second. The robot model owns frames, joint order, limits, transmissions and command validity. Controllers submit canonical intent; they do not define robot semantics.

## Control path

```text
controller source
-> controller adapter
-> ControlIntent
-> command resolver
-> dVRK patient-side model
-> RobotCommand
-> Isaac articulation command
-> USD/PhysX articulated robot
```

The architecture prevents a leader device, such as an SO-101, from becoming the hidden coordinate system of the simulator. SO-101, SpaceMouse, XR controllers, keyboard/mouse input, learned policies and UDP/ROS2 clients are all adapters.

## Frames

Milestone 0 uses explicit homogeneous transforms throughout:

- Rotation angles are radians.
- Linear distances are metres.
- Homogeneous transforms are 4 by 4 matrices.
- Frame composition uses left-to-right matrix multiplication, with `T_world_child = T_world_parent @ T_parent_child`.

The initial frame helpers live in `src/leonardo/model/transforms.py`.

## PSM model

The PSM logical joint vector is:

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

Milestone 0 implements a scaffold FK that exposes named frames and preserves the logical joint vector. The scaffold deliberately avoids false mechanical precision. Constants that require confirmation from the dVRK User Guide, dVRK shared PSM kinematic files or CAD/USD assets are marked as TODOs in code.

The remote centre of motion is part of the PSM design constraint. Milestone 1 must encode this in the authored articulation and validation checks rather than treating it as a visual transform trick.

## ECM model

The ECM logical joint vector is:

```text
q_ecm = [
  outer_yaw,
  outer_pitch,
  insertion,
  roll
]
```

Milestone 0 provides the same explicit scaffold approach as the PSM: stable joint order, named frames and unit conventions without claiming final calibrated geometry.

## SUJ model

The setup joints are not teleoperation motion. SUJ state defines the setup transform from the cart to each active arm base:

```text
T_world_arm_base = T_world_cart @ T_cart_suj @ T_suj_active_arm_base
```

The SUJ state includes a brake/locked flag. Runtime control must not silently move setup joints while treating them as PSM or ECM teleoperation axes.

## 8 mm Large Needle Driver

The first supported instrument is the 8 mm Large Needle Driver, part number 400006. The public dVRK User Guide gives its disk-to-tool coupling matrix and tool wrist DH parameters.

The implemented coupling maps disk coordinates to tool signal coordinates:

```text
[roll, pitch, yaw, grip]^T = C @ [disk1, disk2, disk3, disk4]^T
```

Milestone 0 assumes disk and tool signal coordinates are radians and the coupling matrix is dimensionless. The inverse uses `numpy.linalg.solve`, not a hand-written inverse.

Only this instrument is configured initially. Other instruments must not appear in UI or config until their kinematic and transmission model is implemented and tested.

## DH parameters

`src/leonardo/model/dh.py` implements standard DH transforms:

```text
T = RotZ(theta) @ TransZ(d) @ TransX(a) @ RotX(alpha)
```

Modified DH is included as a documented helper only:

```text
T = RotX(alpha) @ TransX(a) @ RotZ(theta) @ TransZ(d)
```

Milestone 1 must decide which convention is used for each imported dVRK source table and keep that convention explicit in code and tests.

## Isaac Sim mapping

The Isaac layer must be articulation-centric:

- authored joints and constraints represent motion;
- drives, limits, masses, inertias and colliders are configured on the USD asset;
- runtime commands are applied as articulation actions;
- validation checks fail assets that depend on visual-only motion or direct USD drive target mutation.

Isaac asset generation and validation are milestone 1 work.

