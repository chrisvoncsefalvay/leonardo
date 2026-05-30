# dVRK patient-side kinematics and control

## Purpose

LeOnardo models the dVRK patient-side system as an authoritative robot model
with a controller-independent control runtime. The model owns frames, joint
order, limits, transmissions, units and command validity. Controllers emit
intent; they do not define kinematics or simulator behaviour.

Primary sources:

- dVRK wiki: <https://github.com/jhu-dvrk/sawIntuitiveResearchKit/wiki>
- dVRK User Guide, January 2019: <https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>
- dVRK configuration documentation: <https://dvrk.readthedocs.io/main/pages/configuration/overview.html>
- Isaac Sim robot setup documentation: <https://docs.isaacsim.omniverse.nvidia.com/5.1.0/robot_setup/index.html>
- Isaac Sim articulation controller documentation: <https://docs.isaacsim.omniverse.nvidia.com/5.1.0/robot_simulation/articulation_controller.html>

LeOnardo is a patient-side robot model and control runtime. It is not an
SO-101-to-PSM bridge. SO-101, keyboard/mouse, SpaceMouse, XR controllers,
policies and network clients are controller sources. They emit intent. They do
not define the robot.

## Diagram sources

Mermaid source files are kept under `docs/images/src/`:

- `patient-side-architecture.mmd`
- `controller-abstraction.mmd`
- `psm-chain.mmd`
- `ecm-chain.mmd`
- `suj-setup-transform.mmd`
- `lnd-transmission.mmd`

Generated SVG or PNG outputs belong under `docs/images/generated/` when a
Mermaid or Graphviz renderer is available.

## Patient-side architecture

```mermaid
flowchart LR
    Cart[Patient-side cart]
    SUJ[Setup joints]
    PSM1[PSM1 active arm]
    PSM2[PSM2 active arm]
    ECM[ECM active arm]
    LND1[8 mm Large Needle Driver]
    LND2[8 mm Large Needle Driver]
    Scope[Stereo endoscope]

    Cart --> SUJ
    SUJ --> PSM1
    SUJ --> PSM2
    SUJ --> ECM
    PSM1 --> LND1
    PSM2 --> LND2
    ECM --> Scope
```

The patient-side cart carries passive or setup positioning structure and active
manipulator arms. The active manipulator arms are the PSMs and ECM. The SUJ
changes the base pose of each active arm. The active arm joint vectors then move
relative to those base frames.

The dVRK User Guide describes the PSMs as 7-DOF active manipulators that move
instruments about a mechanically fixed remote centre. It describes the ECM as a
4-DOF active manipulator for the stereo endoscope. It also describes setup
structure transforms for the full da Vinci Classic system.

LeOnardo keeps these roles separate:

- `PSM`: active patient-side manipulator for tools.
- `ECM`: active camera manipulator.
- `SUJ`: setup state that positions active arm bases.
- `instrument`: tool-specific wrist, jaw and transmission model.
- `controller`: input source adapter that emits a `ControlIntent`.

## Controller abstraction

```mermaid
flowchart LR
    Keyboard[Keyboard mouse]
    SpaceMouse[SpaceMouse]
    XR[XR controllers]
    SO101[SO-101 leaders]
    Policy[Learned policy]
    Network[UDP ROS2 client]

    Intent[ControlIntent]
    Resolver[Command resolver]
    Model[dVRK patient-side model]
    Command[RobotCommand]
    Isaac[Isaac articulation]

    Keyboard --> Intent
    SpaceMouse --> Intent
    XR --> Intent
    SO101 --> Intent
    Policy --> Intent
    Network --> Intent
    Intent --> Resolver
    Resolver --> Model
    Model --> Command
    Command --> Isaac
```

The controller boundary is deliberately narrow. A controller may produce joint
positions, joint velocities, Cartesian twists, pose deltas, camera twists or
setup pose requests. The resolver decides whether that intent is valid for the
current robot and mode.

## Coordinate and unit conventions

LeOnardo uses SI units internally:

- angles: radians;
- distances: metres;
- torques: Nm;
- forces: N;
- time: seconds;
- homogeneous transforms: 4 by 4 matrices;
- vectors: ordered according to the named logical joint vector.

The dVRK configuration documentation states that configuration files use SI
units. The Isaac articulation controller documentation states that commanded
angular units are radians, while USD-authored angles are degrees and converted by
the controller. LeOnardo therefore keeps runtime commands in radians/metres and
treats USD degrees as an authoring detail at the Isaac boundary.

For a homogeneous transform `T_a_b`, the left subscript is the parent frame and
the right subscript is the child frame. Composition is:

```text
T_a_c = T_a_b @ T_b_c
```

The dVRK User Guide DH convention is not the same ordering as classical standard
DH. It describes moving from frame `n` to `n+1` by translating and rotating about
the current x-axis, then translating and rotating about the new z-axis. In
LeOnardo notation:

```text
A_i(a_i, alpha_i, d_i, theta_i)
  = TransX(a_i) @ RotX(alpha_i) @ TransZ(d_i) @ RotZ(theta_i)
```

This is the convention to use for User Guide PSM, ECM and tool tables. The pure
Python helper `modified_dh` matches this order.

## PSM

### Role

The patient-side manipulator is the active surgical tool arm. The PSM provides
outer yaw, outer pitch, insertion and tool roll through the base arm and adapter
mechanism. The attached instrument supplies the wrist and jaw behaviour.

The base arm and instrument must not be collapsed into one controller-specific
transform stack. In LeOnardo, the PSM owns the active arm chain and delegates
tool-specific transmission and wrist details to the instrument model.

### Logical joint vector

LeOnardo uses this logical PSM vector:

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

The User Guide Table 5 uses these PSM joint labels and interpretations. Source:
dVRK User Guide, January 2019, Table 5,
<https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>.

| LeOnardo name | User Guide label | Type | Physical interpretation |
| --- | --- | --- | --- |
| `outer_yaw` | Outer Yaw | revolute | Yaws the whole PSM/instrument about the remote centre relative to the mounting base. |
| `outer_pitch` | Outer Pitch | revolute | Pitches the instrument about the remote centre. |
| `insertion` | In/Out or Insertion | prismatic | Moves the instrument shaft into or out of the patient. |
| `tool_roll` | Outer Roll | revolute | Rolls the instrument shaft. |
| `wrist_pitch` | Wrist Pitch | revolute | Proximal wrist pitch for standard 8 mm instruments. |
| `wrist_yaw` | Wrist Yaw | revolute signal | Coordinated distal wrist/gripper motion represented as logical yaw after coupling resolution. |
| `jaw` | Wrist Yaw 2 / jaw contribution | revolute signal | Gripper opening/closing signal after tool coupling resolution. |

The last two User Guide wrist rows are mechanically coupled. LeOnardo names the
resolved instrument-space signals `wrist_yaw` and `jaw` because these are the
control quantities exposed by the canonical PSM model.

### RCM concept

The remote centre of motion is the mechanically fixed fulcrum point that stays
invariant while the PSM yaw, pitch and insertion axes move. The RCM is not a
visual trick and not a post-hoc transform correction. It is a modelling
constraint:

```text
outer_yaw and outer_pitch rotate about the RCM
insertion translates along the shaft axis through the RCM
tool_roll rotates the shaft axis
```

For Isaac, this means the authored articulation must preserve the RCM through
joint placement, constraints and validation. A controller adapter must never
enforce the RCM by directly mutating USD transforms.

### Frame chain

```mermaid
flowchart LR
    Base[PSM base]
    Yaw[outer_yaw q1]
    Pitch[outer_pitch q2]
    Insert[insertion q3]
    Roll[tool_roll q4]
    WPitch[wrist_pitch q5]
    WYaw[wrist_yaw q6]
    Tip[tool control point]
    Jaw[jaw signal]

    Base --> Yaw --> Pitch --> Insert --> Roll --> WPitch --> WYaw --> Tip
    WYaw -. tool coupling .-> Jaw
```

LeOnardo frame names:

```text
T_world_cart
T_cart_suj_arm_i
T_suj_arm_i_psm_i_base
T_psm_base_outer_yaw
T_outer_yaw_outer_pitch
T_outer_pitch_insertion
T_insertion_tool_roll
T_tool_roll_wrist_pitch
T_wrist_pitch_wrist_yaw
T_wrist_yaw_tool_tip
```

### DH parameter table

The following table is transcribed from the dVRK User Guide, January 2019,
Table 6, using ASCII names for the symbols:
<https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>.

| Frame | Joint name | Type | a | alpha | D | theta |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | Outer Yaw | 1 | 0 | pi/2 | 0 | q1 + pi/2 |
| 2 | Outer Pitch | 1 | 0 | -pi/2 | 0 | q2 - pi/2 |
| 3 | In/out or Insertion | 2 | 0 | pi/2 | q3 - l_RCC | 0 |
| 4 | Outer Roll | 1 | 0 | 0 | l_tool | q4 |
| 5 | Wrist Pitch | 1 | 0 | -pi/2 | 0 | q5 - pi/2 |
| 6 | Wrist Yaw | 1 | l_Pitch2Yaw | -pi/2 | 0 | q6 - pi/2 |
| 7 | End Effector | 0 | 0 | -pi/2 | l_Yaw2CtrlPnt | 0 |

The same table gives these geometric constants:

| Constant | Value | Unit | Meaning |
| --- | --- | --- | --- |
| `l_RCC` | 0.4318 | m | RCM offset used in insertion row. |
| `l_tool` | 0.4162 | m | Tool shaft/tool row z-offset. |
| `l_Pitch2Yaw` | 0.0091 | m | Wrist pitch to yaw x-offset. |
| `l_Yaw2CtrlPnt` | 0.0102 | m | Wrist yaw to control-point z-offset. |

### FK equations

Using the User Guide DH convention:

```text
A_i = TransX(a_i) @ RotX(alpha_i) @ TransZ(D_i) @ RotZ(theta_i)

T_psm_base_tool_tip =
  A_1(q1) @
  A_2(q2) @
  A_3(q3) @
  A_4(q4) @
  A_5(q5) @
  A_6(q6) @
  A_7
```

For LeOnardo logical names:

```text
q1 = outer_yaw
q2 = outer_pitch
q3 = insertion
q4 = tool_roll
q5 = wrist_pitch
q6 = wrist_yaw
```

The `jaw` coordinate is not included in the centreline FK above unless the
simulation is resolving gripper collision geometry. Jaw motion is a tool-specific
branch attached after the wrist.

### Joint limits

The User Guide provides one example PSM calibration file with joint-range lower
and upper limits. The guide states these are physical joint limits represented in
radians according to the DH convention, but also says users should use the
calibration files for their own hardware. Treat the following table as an
example, not a universal PSM limit set. Source: dVRK User Guide, January 2019,
PSM calibration section,
<https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>.

| Joint | Example lower | Example upper | Unit |
| --- | ---: | ---: | --- |
| q1 | -1.605 | 1.5994 | rad |
| q2 | -0.93556 | 0.94249 | rad |
| q3 | -0.002444 | 0.24001 | rad-equivalent in guide row; model uses m for insertion |
| q4 | -3.0456 | 3.0485 | rad |
| q5 | -3.0414 | 3.0528 | rad |
| q6 | -3.0481 | 3.0376 | rad |
| q7 | -3.0498 | 3.0399 | rad |

Open issue: the calibration row labels all seven values as radians. The PSM
logical insertion coordinate is a prismatic joint and LeOnardo uses metres for
runtime insertion. The site calibration conversion path must be verified before
these limits are used as enforcement values.

### Base arm and instrument separation

The base PSM chain owns:

```text
outer_yaw
outer_pitch
insertion
tool_roll adapter output
```

The instrument owns:

```text
tool_roll signal
wrist_pitch signal
wrist_yaw signal
jaw signal
disk-to-tool coupling
tool-specific DH constants
jaw limits
tooltip offset
```

This separation is required because the dVRK configuration documentation treats
kinematics and instrument files as separate shared configuration categories. It
also describes instrument definition files as the place where tool DH
parameters, actuator-to-joint coupling, jaw limits and torque limits live.

## ECM

### Role

The endoscopic camera manipulator is the active camera arm. It moves the
endoscope about its remote centre with yaw, pitch, insertion and roll.

LeOnardo uses this logical ECM vector:

```text
q_ecm = [
  outer_yaw,
  outer_pitch,
  insertion,
  roll
]
```

### Joint list and frame chain

The User Guide Table 9 describes the ECM joints as qualitatively the same as the
first four PSM joints. Source: dVRK User Guide, January 2019, Table 9,
<https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>.

| LeOnardo name | User Guide label | Type | Physical interpretation |
| --- | --- | --- | --- |
| `outer_yaw` | Outer Yaw | revolute | Yaws the endoscope about the remote centre. |
| `outer_pitch` | Outer Pitch | revolute | Pitches the endoscope about the remote centre. |
| `insertion` | In/Out or Insertion | prismatic | Moves the endoscope along its shaft axis. |
| `roll` | Outer Roll | revolute | Rolls the endoscope shaft. |

```mermaid
flowchart LR
    Base[ECM base]
    Yaw[outer_yaw q1]
    Pitch[outer_pitch q2]
    Insert[insertion q3]
    Roll[roll q4]
    Endoscope[zero degree stereo endoscope]
    Camera[ECM camera/control frame]

    Base --> Yaw --> Pitch --> Insert --> Roll --> Endoscope --> Camera
```

LeOnardo frame names:

```text
T_world_cart
T_cart_suj_ecm
T_suj_ecm_base
T_ecm_base_outer_yaw
T_outer_yaw_outer_pitch
T_outer_pitch_insertion
T_insertion_roll
T_roll_camera
```

### DH parameter table

The following table is transcribed from the dVRK User Guide, January 2019,
Table 10, which is labelled for a POC zero degree stereo endoscope:
<https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>.

| Frame | Joint name | Type | a | alpha | D | theta |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | Outer Yaw | 1 | 0 | pi/2 | 0 | pi/2 |
| 2 | Outer Pitch | 1 | 0 | -pi/2 | 0 | -pi/2 |
| 3 | In/out or Insertion | 2 | 0 | pi/2 | -len_RCC | 0 |
| 4 | Outer Roll | 1 | 0 | 0 | ScopeLen | 0 |
| 5 | unnamed | 1 | 0 | -pi/2 | 0 | -pi/2 |
| 6 | unnamed | 1 | 0 | -pi/2 | 0 | -pi/2 |
| 7 | unnamed | 0 | 0 | -pi/2 | 0 | 0 |

The same table gives:

| Constant | Value | Unit | Meaning |
| --- | --- | --- | --- |
| `len_RCC` | 0.3822 | m | ECM RCM offset. |
| `ScopeLen` | 0.3829 | m | Scope length term. |

The User Guide ECM table as printed does not include explicit `q1` to `q4`
terms in the `theta` or `D` cells. Because the text says the ECM joints are
qualitatively the same as the first four PSM joints, LeOnardo treats the
variable model below as an inference that must be validated against dVRK shared
kinematic files and a real or reference ECM asset.

### FK equations

Published home/table transform:

```text
T_ecm_base_camera_home =
  A_1(pi/2) @
  A_2(-pi/2) @
  A_3(D = -len_RCC, theta = 0) @
  A_4(D = ScopeLen, theta = 0) @
  A_5(-pi/2) @
  A_6(-pi/2) @
  A_7(0)
```

LeOnardo provisional active coordinate model:

```text
A_1(q1) = A(a = 0, alpha = pi/2,  D = 0,              theta = q1 + pi/2)
A_2(q2) = A(a = 0, alpha = -pi/2, D = 0,              theta = q2 - pi/2)
A_3(q3) = A(a = 0, alpha = pi/2,  D = q3 - len_RCC,   theta = 0)
A_4(q4) = A(a = 0, alpha = 0,     D = ScopeLen,       theta = q4)
A_5     = A(a = 0, alpha = -pi/2, D = 0,              theta = -pi/2)
A_6     = A(a = 0, alpha = -pi/2, D = 0,              theta = -pi/2)
A_7     = A(a = 0, alpha = -pi/2, D = 0,              theta = 0)

T_ecm_base_camera =
  A_1(q1) @ A_2(q2) @ A_3(q3) @ A_4(q4) @ A_5 @ A_6 @ A_7
```

### Camera and control frame

The ECM camera frame is not identical to a user controller frame. A camera twist
intent needs explicit frame metadata:

- `ecm_base` for robot-base commands;
- `camera` for camera-local pan/tilt/roll/zoom-like commands;
- `world` or `cart` only after a known setup transform is available.

Camera control must not be implemented as a special keyboard/mouse runtime
path. It is an intent mode resolved against the ECM model.

## SUJ

### Role

The setup joints position active arm bases relative to the patient-side cart.
They are setup state, not teleoperation motion.

```mermaid
flowchart LR
    World[world]
    Cart[cart]
    SUJ[SUJ arm i]
    Base[active arm base]
    Active[PSM or ECM active chain]

    World -->|T_world_cart| Cart
    Cart -->|T_cart_suj_arm_i q_suj_i| SUJ
    SUJ -->|T_suj_arm_i_active_arm_base| Base
    Base --> Active
```

LeOnardo composition:

```text
T_world_arm_base =
  T_world_cart @
  T_cart_suj_arm_i(q_suj_i) @
  T_suj_arm_i_active_arm_base
```

### Setup and braking behaviour

The User Guide gives setup structure transforms and DH parameter tables for the
full da Vinci Classic setup arms. It also documents setup joint clutch switches
on the PSM and brake behaviour for ECM axes 1, 2 and 3. Source: dVRK User Guide,
January 2019, setup structure, PSM connector appendix and ECM hardware sections,
<https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>.

The current dVRK configuration documentation says SUJ configuration files are
not generated automatically, vary by SUJ type and may contain DH parameters,
calibration data or fixed 4 by 4 transforms depending on Classic, Si or Fixed
SUJ configuration:
<https://dvrk.readthedocs.io/main/pages/configuration/suj.html>.

LeOnardo therefore models SUJ state as:

```text
q_suj_i
brake_state_i
T_world_cart
T_cart_suj_arm_i(q_suj_i)
T_suj_arm_i_active_arm_base
```

The active arm sees only the resulting base transform. Teleoperation does not
drive SUJ joints. A setup pose request must use `ControlTarget.SUJ` and must
pass through setup-specific safety checks.

### How SUJ affects active arms

For each active arm:

```text
T_world_tool =
  T_world_arm_base @ T_arm_base_tool
```

For a PSM:

```text
T_world_tool_tip =
  T_world_psm_base @ T_psm_base_tool_tip(q_psm, instrument)
```

For the ECM:

```text
T_world_camera =
  T_world_ecm_base @ T_ecm_base_camera(q_ecm)
```

If the SUJ changes, `T_world_psm_base` or `T_world_ecm_base` changes. The active
joint vectors do not change meaning.

## 8 mm Large Needle Driver

### Role and coordinates

The first supported instrument is the 8 mm Large Needle Driver, part number
400006. It supplies the wrist and jaw model for the PSM.

Logical tool coordinates:

```text
tool = [
  roll,
  pitch,
  yaw,
  grip
]
```

Transmission coordinates:

```text
disk = [
  disk_1,
  disk_2,
  disk_3,
  disk_4
]
```

```mermaid
flowchart LR
    D1[disk 1]
    D2[disk 2]
    D3[disk 3]
    D4[disk 4]
    Matrix[4 by 4 coupling matrix C]
    Roll[roll]
    Pitch[pitch]
    Yaw[yaw]
    Grip[grip jaw]

    D1 --> Matrix
    D2 --> Matrix
    D3 --> Matrix
    D4 --> Matrix
    Matrix --> Roll
    Matrix --> Pitch
    Matrix --> Yaw
    Matrix --> Grip
```

### Coupling matrix

The following matrix is transcribed from the dVRK User Guide, January 2019,
Appendix C, 8 mm Large Needle Driver, part number 400006:
<https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>.

```text
[roll]   [-1.56323325   0.0          0.0          0.0       ] [disk_1]
[pitch]  [ 0.0          1.01857984   0.0          0.0       ] [disk_2]
[yaw]  = [ 0.0         -0.830634273  0.608862987  0.608862987] [disk_3]
[grip]   [ 0.0          0.0         -1.21772597   1.21772597 ] [disk_4]
```

LeOnardo constant:

```text
C_lnd_8mm =
  [[-1.56323325,   0.0,          0.0,          0.0],
   [ 0.0,          1.01857984,   0.0,          0.0],
   [ 0.0,         -0.830634273,  0.608862987,  0.608862987],
   [ 0.0,          0.0,         -1.21772597,   1.21772597]]
```

Mapping:

```text
tool = C_lnd_8mm @ disk
disk = solve(C_lnd_8mm, tool)
```

The inverse must use a linear solve or an explicitly tested inverse. Do not
hand-code the inverse from inspection.

### Instrument DH parameters

The following table is transcribed from the same User Guide appendix. The guide
labels the columns as `l`, `a`, `d` and `q`; this document maps them to the
same DH convention used above: x-offset, x-rotation, z-offset and z-rotation.

| Frame | l [m] | a | d [m] | q |
| --- | ---: | --- | ---: | --- |
| 1 | 0.0 | 0.0 | 0.4162 | qroll |
| 2 | 0.0 | -90 deg | 0.0 | qpitch - 90 deg |
| 3 | 0.0091 | -90 deg | 0.0 | qyaw - 90 deg |
| 4 | 0.0 | -90 deg | 0.0 | 0.0 |
| 5 | 0.0 | 0.0 | 0.0 | 0.0 |
| 6 | 0.0 | 0.0 | 0.0 | 0.0 |

This table is consistent with the PSM table constants `l_tool = 0.4162 m` and
`l_Pitch2Yaw = 0.0091 m`.

### Signal and torque limits

The following values are transcribed from the same User Guide appendix.

| Signal | Lower | Upper | Unit |
| --- | ---: | ---: | --- |
| roll | -260 | 260 | deg |
| pitch | -80 | 80 | deg |
| yaw | -80 | 80 | deg |
| grip | 0 | 30 | deg |

| Signal | Lower | Upper | Unit |
| --- | ---: | ---: | --- |
| roll | -0.33 | 0.33 | Nm |
| pitch | -0.25 | 0.25 | Nm |
| yaw | -0.20 | 0.20 | Nm |
| grip | -0.16 | 0.16 | Nm |

LeOnardo runtime code should convert degree limits to radians when enforcing
position bounds.

### Jaw and grip convention

The public table names the fourth signal `Grip` and gives a signal range of
`0 deg` to `30 deg`. LeOnardo maps this signal to `jaw` in the canonical PSM
logical vector.

The sign and exact geometric interpretation of grip as jaw opening angle,
single-jaw angle, included jaw angle or actuator-space grasp signal must be
validated against current dVRK tool JSON files and an Isaac collision model.
Until that validation is complete:

- `grip` is the source-table signal name;
- `jaw` is the LeOnardo logical PSM name;
- positive `jaw` means increasing the source `Grip` signal;
- contact force and two-jaw geometry are not inferred from this scalar alone.

## Control logic math

### Intent contract

```text
ControlIntent(
  source_id,
  target,
  mode,
  frame,
  values,
  buttons,
  clutch,
  scale,
  timestamp_s
)
```

The target is one of:

```text
PSM1, PSM2, ECM, SUJ
```

The mode is one of:

```text
joint_position
joint_velocity
cartesian_twist
pose_delta
camera_twist
setup_pose
```

### Joint-space command

Joint-space position intent:

```text
q_desired_named = intent.values
q_scaled_named = scale * q_desired_named
q_limited = project_to_joint_limits(q_scaled_named)
q_rate_limited = rate_limit(q_previous, q_limited, dt)
RobotCommand(mode = joint_position, values = q_rate_limited)
```

Joint velocity intent:

```text
qdot_desired_named = intent.values
qdot_scaled_named = scale * qdot_desired_named
q_next = q_current + qdot_scaled_named * dt
q_next = project_to_joint_limits(q_next)
RobotCommand(mode = joint_position or joint_velocity, values = q_next or qdot)
```

The runtime must not silently convert a velocity command into a position command
unless the command metadata records that conversion.

### Cartesian pose and twist command

For a Cartesian twist expressed in frame `F`:

```text
V_F = [vx, vy, vz, wx, wy, wz]
V_base = Adjoint(T_base_F) @ V_F
qdot = solve_constrained(J(q), V_base)
```

For a pose delta:

```text
T_base_tip_desired =
  T_base_reference @ exp(se3(delta))
q_desired = IK(T_base_tip_desired, q_seed)
```

Milestone 1 documentation does not implement IK. It defines the boundary:
Cartesian modes are robot-model operations, not controller operations. A
controller may ask for a twist or pose delta; it does not decide PSM kinematics.

### Clutching

Clutching suppresses motion while preserving controller state for
re-referencing:

```text
if intent.clutch:
    do not emit active robot motion
    update controller reference state if the adapter supports it
```

For MTM-like or SO-101-like leaders, clutching is a controller re-reference
operation. For keyboard/mouse, it is simply a motion gate unless explicit state
is added.

### Scaling

Scaling is explicit:

```text
value_robot = intent.scale * value_controller
```

Scaling must record source frame and target units. Different control modes need
different scale semantics:

- joint position: unitless factor applied to named joint values;
- joint velocity: unitless factor applied to named joint rates;
- Cartesian twist: translational and rotational components may need separate
  scale parameters;
- pose delta: translational delta is metres, rotational delta is radians.

### Frame selection

Every non-joint command must name a frame:

```text
psm_base
tool_tip
camera
cart
world
controller_source
```

Frame conversion belongs in the resolver/model layer:

```text
V_target = Adjoint(T_target_source) @ V_source
```

Controller adapters are not allowed to hide robot frame transforms.

### Safety projection

Safety projection is an ordered filter over candidate commands:

```text
candidate = resolve(intent)
candidate = enforce_units(candidate)
candidate = enforce_joint_limits(candidate)
candidate = enforce_rate_limits(candidate)
candidate = enforce_rcm(candidate)
candidate = enforce_collision_guards(candidate)
candidate = enforce_workspace_limits(candidate)
```

Each projection must either:

- return an allowed command with diagnostic metadata; or
- reject the command with a reason.

### Joint limit enforcement

Joint limit enforcement is per target and per instrument:

```text
q_min[target, joint] <= q[joint] <= q_max[target, joint]
```

PSM insertion and instrument jaw limits need special care because public guide
tables mix arm calibration examples, tool signal limits and mechanically coupled
signals. Enforcement must cite the source of each limit set.

### Rate limiting

Rate limiting applies after frame conversion and before command emission:

```text
dq = q_desired - q_previous
dq_limited = clip(dq, -rate_limit * dt, rate_limit * dt)
q_command = q_previous + dq_limited
```

Velocity commands are bounded directly:

```text
qdot_command = clip(qdot_desired, -qdot_max, qdot_max)
```

### RCM preservation

RCM preservation is a robot-model constraint:

```text
distance(line(shaft_axis), rcm_point) <= tolerance
```

For a well-authored articulation, this should be true by construction. The
validator should still measure it over sampled joint states to catch bad joint
origins, incorrect transform order or a controller path that bypasses the model.

### Controller source independence

The resolver must be indifferent to source:

```text
same ControlIntent -> same RobotCommand
```

Source-specific behaviour is allowed only before the intent boundary, for
example debouncing keys, reading a SpaceMouse device or converting SO-101 joint
readings into a canonical intent.

## Isaac mapping

### Layering

The Isaac Sim asset structure documentation recommends preserving source assets
and layering simulation features such as physics, sensors and controls. LeOnardo
uses that pattern:
<https://docs.isaacsim.omniverse.nvidia.com/5.1.0/robot_setup/asset_structure.html>.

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

### Articulation requirements

The Isaac articulation controller accepts joint position, velocity and effort
commands through articulation actions. LeOnardo therefore maps `RobotCommand` to
joint-named articulation actions rather than directly mutating USD drive target
attributes at runtime:
<https://docs.isaacsim.omniverse.nvidia.com/5.1.0/robot_simulation/articulation_controller.html>.

Required USD modelling:

| Concept | USD/Isaac representation | Notes |
| --- | --- | --- |
| PSM outer yaw | articulated revolute joint | Axis and origin must preserve RCM. |
| PSM outer pitch | articulated revolute joint | Coupled geometrically through RCM placement, not controller math. |
| PSM insertion | articulated prismatic joint | Runtime units are metres. |
| PSM tool roll | articulated revolute joint or instrument adapter output | Must align with tool shaft axis. |
| PSM wrist pitch/yaw | articulated revolute joints or validated mimic/transmission set | Must match LND kinematic table and coupling. |
| PSM jaw | gripper articulation or mimic pair | Logical `jaw` controls collision geometry for jaws. |
| ECM yaw/pitch | articulated revolute joints | Must preserve ECM RCM. |
| ECM insertion | articulated prismatic joint | Runtime units are metres. |
| ECM roll | articulated revolute joint | Drives endoscope shaft roll. |
| SUJ setup joints | fixed transform or setup-only articulated chain | Not driven by teleoperation commands. |
| Rigid mounts/adapters | fixed joints | Use fixed joints where no runtime motion exists. |
| Disk-to-tool coupling | metadata plus resolver/transmission relation | Do not encode as UI magic transforms. |
| Drives | PhysX/Isaac drive settings | Position/velocity/effort modes must match command type. |
| Collision geometry | simplified colliders per moving rigid body | Required for contact, validation and future tasks. |
| Visual meshes | non-authoritative display geometry | Visuals must follow physics, not the reverse. |
| Metadata/config | USD custom attributes plus repository configs | Store units, logical joint names and source table references. |

### Fixed joints

Use fixed joints for:

- sterile adapter rigid mounting when not modelled as an attach/detach mechanism;
- fixed camera optical frame offsets;
- source mesh grouping that should move as one rigid body;
- fixed SUJ variants where registration supplies the active arm base transform.

### Mimic and transmission relations

Use mimic or transmission metadata when a single logical command drives multiple
physical joints or when physical disks map to tool signals. The LND coupling is
the first required relation:

```text
tool = C_lnd_8mm @ disk
```

The runtime resolver owns the numeric mapping. Isaac metadata should make the
relation auditable and should let validators check that named joints and drives
exist.

### Drives

Every actuated joint needs explicit drive metadata:

```text
drive mode
stiffness
damping
max force or torque
unit convention
logical joint name
```

No controller source should write a drive target directly. The runtime path is:

```text
ControlIntent -> RobotCommand -> ArticulationAction -> apply_action
```

### Collision geometry

Collision geometry is required for:

- PSM arm links;
- instrument shaft;
- wrist links;
- jaw bodies;
- endoscope shaft and distal camera body;
- cart and setup structure where contact is relevant to validation or tasks.

Collision meshes must be authored as simplified physical geometry. They cannot
be inferred from dark, complex visual meshes at runtime.

### Metadata and validation

Validation must check:

- logical joint vector order;
- joint names and units;
- RCM preservation over sampled states;
- DH-source constants against config metadata;
- drive existence for actuated joints;
- fixed joint use for rigid offsets;
- collision presence for moving bodies;
- LND coupling matrix and inverse consistency;
- absence of controller-specific robot-model names;
- absence of direct runtime USD target mutation in controller adapters.

## Open modeling questions

1. The ECM User Guide DH table omits explicit `q1` to `q4` variables. The
   provisional LeOnardo ECM FK applies variables analogously to the first four
   PSM joints, but this must be verified against current dVRK shared kinematic
   files and an ECM reference asset.
2. The PSM calibration example lists all seven joint range values as radians,
   including insertion. LeOnardo uses metres for insertion. The site-specific
   conversion from potentiometer calibration to insertion metres must be
   verified before enforcing these values.
3. The LND `Grip` signal range is public, but the exact jaw geometry convention
   for collision bodies needs validation against dVRK tool JSON, CAD or a
   measured reference model.
4. The SUJ setup transforms in the User Guide are for a da Vinci Classic setup.
   Si and fixed SUJ configurations use different files and may contain either DH
   parameters or direct 4 by 4 active-arm transforms.
5. Tool roll appears both as PSM outer roll and as the first LND tool signal.
   The exact adapter boundary between PSM joint 4, sterile adapter disks and
   instrument roll must be validated in the Isaac asset.
6. Public torque limits for LND signals are tool signal limits, not necessarily
   Isaac drive limits. Drive gains and limits need a separate modelling pass.
7. RCM validation tolerance has not been selected. It should be derived from
   source model precision, USD asset scale and simulation stability tests.
