# Suturing workflow

LeOnardo treats suturing as a sequence of explicit task phases rather than one free-form manipulation problem. The current suturing scene exposes simple target frames under `/World/Task/SutureWorkflow`, so teleoperation overlays, scripted checks, and later policy inputs can all refer to the same task landmarks.

## Task phases

1. `needle_pickup`: the left PSM grasps the needle near the tip.
2. `handoff`: the right PSM grasps near the base while the left PSM still holds.
3. `needle_throw`: the right PSM drives the curved needle through the insertion and exit targets.
4. `pull_through`: the right PSM releases, regrasps, and pulls the protruding suture through.
5. `knot_tie`: the right PSM wraps the suture around the left PSM; the left PSM grasps the loose end.

The included target frames mark pickup, handoff, insertion, exit, and pull-through positions. They are deliberately plain USD `Xform` prims so the workflow remains inspectable and easy to reuse.

## Runtime mechanics

- The suturing scene uses the particle needle asset and deformable phantom asset shipped in `assets/`.
- The support plane is authored directly below the phantom. Physics startup is kept conservative so pressing play does not move the workcell out of the task frame.
- The left PSM is orange and the right PSM is green to keep bimanual orientation unambiguous.
- The SO-101-to-dVRK bridge maps leader poses into PSM drive targets, clamps against PSM joint limits, and maps clamped targets back into SO-101 feedback poses.
- The large needle driver exposes one more wrist/tool degree of freedom than the SO-101 leader, so LeOnardo exposes per-side manual DOF controls for tool yaw, base pitch trim, and Y translation.
- Limit feedback is rate-limited in normalized SO-101 units and can servo the leader back toward a reachable pose when simulated PSM limits or workspace boundaries are hit.
- The local grasp runtime uses temporary fixed joints: closing a jaw near a graspable needle body creates an attachment, and opening the jaw releases it.
- Handoff is supported by allowing both PSMs to attach during the overlap phase; the first arm releases after the second has secured the needle.
- The task runtime advances from pickup to handoff when the left PSM holds the needle, and then to needle throw after a bimanual handoff.

## Stitch and pull-through signals

The stitch runtime turns insertion and exit target crossings into task-level stitch anchors. Accepted puncture events require:

- the configured PSM to be holding the needle,
- the needle to be inside the target window near the phantom surface,
- downward approach at insertion,
- exit after insertion with enough lateral travel,
- and a contact-like deformable proximity sample for the relevant target.

Accepted events author runtime attachment prims under `/World/Task/RuntimeStitches`. Rejected and accepted reasons are surfaced in telemetry so a user can distinguish "wrong side holding" from "insufficient descent" or "outside target threshold".

After insertion and exit anchors exist, the pull-through runtime expects the right PSM to pull the needle and thread past the exit target along the insertion-to-exit axis while staying inside a configured corridor. Once that pull is complete and the right gripper releases, the workflow publishes knot readiness. This is a deterministic task signal for teleop and dataset collection, not a full replacement for high-fidelity knot physics.

## Deformable physics path

LeOnardo separates "usable teleoperation now" from "high-fidelity suturing physics later". The current path is:

1. Use fixed-joint grasping for needle pickup and handoff.
2. Keep particle/deformable thread assets in the scene, score pickup and handoff with USD frames, and create runtime thread-to-tissue attachments at accepted puncture-window events.
3. Use the current pull-through runtime as a clean `ready_for_knot` task label.
4. Continue using deformable collision-point proximity as the active stitch-gate signal until native Isaac deformable contact events are reliable for this asset combination.
5. Replace scripted attachment authoring with deformation-driven attachment once the task can run stably with the desired CUDA/PhysX configuration.

## Observation landmarks

The suturing scene includes camera prims aligned with the SutureBot-style observation layout:

- `left_img_dir`
- `right_img_dir`
- `endo_psm1`
- `endo_psm2`

The LeOnardo pane can also author two task-focused camera views, `leonardo_45_task_view` and `leonardo_reverse_task_view`, for a dual viewport layout during bimanual practice.
