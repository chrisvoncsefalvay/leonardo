# Interface reference

Open the LeOnardo panel from `Tools > Robotics > LeOnardo`.

## Workspace view

![Pegboard transfer workspace with rings and PSM instruments](images/pegboard-workspace.png)

The viewport shows the active practice scene. The training props, instruments, ground plane, and active task objects are loaded from the selected scene.

## Scene

- `Task`: chooses the training scene to load.
- `PSM material`: selects the visual material preset for both PSMs.
- `Open Scene`: loads the selected task scene.
- `Apply Material`: reapplies the selected PSM material to the current stage.
- `Dual View`: switches to a camera layout intended for bimanual work.

## Controller

![Controller connection controls](images/controller-panel.png)

- `Active side`: selects left, right, or both PSMs for teleoperation.
- `Open scene on start`: loads the selected task scene before connecting.
- `Play timeline`: starts Isaac Sim playback before driving the PSMs.
- `Connect calibrate`: asks LeRobot to calibrate leaders during connection.
- `Limit feedback`: sends bounded feedback to leader servos when the PSM command is clamped or hits a workspace boundary.
- `Preflight before connect`: verifies the leaders can accept feedback commands before active teleoperation.
- `Left port` and `Right port`: serial ports for the two SO-101 leaders.
- `Left id` and `Right id`: LeRobot device ids for the two leaders.
- `Start`: connects the selected side or sides and begins direct teleoperation.
- `Start Held`: connects while holding the current leader pose, then transitions into teleoperation.
- `Stop`: stops the active bridge loop.
- `Save Config`: writes the current pane settings into the configuration file.
- `Monitor Leader`: reads leader input without driving the PSMs.
- `Zero Monitor`: resets the monitor baseline.
- `Stop Monitor`: stops passive leader monitoring.

## Manual DOF

![Manual DOF split by left and right controller](images/manual-dof-panel.png)

The SO-101 leaders do not expose every dVRK PSM axis. Manual DOF controls are split by controller so each side can be trimmed independently.

- `Tool yaw`: adds independent tool-yaw input for the large needle driver.
- `Base pitch trim`: compensates instrument pitch if the PSM appears too flat after connection.
- `PSM Y shift`: translates the corresponding PSM along the scene Y axis.
- `Apply Manual`: applies the current left and right manual trims.
- `Reset Manual`: returns all manual trims to zero.

## Feedback

![Feedback, mapper, and tool profile controls](images/feedback-mapper-tool-profile.png)

- `Feedback every`: sends limit-feedback updates every N bridge ticks.
- `Feedback step`: caps the amount of feedback motion per update.
- `Servo stiffness`: sets the SO-101 servo torque limit used for holding and feedback.
- `Servo accel`: sets servo acceleration for feedback and guarded alignment.
- `Align on start`: aligns the leaders automatically when a session starts.
- `Hold after align`: keeps leader servos holding after alignment completes.
- `Align step`: maximum alignment motion per tick.
- `Align max delta`: largest allowed per-axis correction during alignment.
- `Align limit margin`: keeps guarded alignment away from extreme leader limits.
- `Align ticks`: maximum number of alignment ticks.
- `Gripper closed`: raw SO-101 gripper value treated as fully closed.
- `Apply Feedback`: applies feedback and servo settings.
- `Zero Gripper`: records the current gripper value as the closed baseline.
- `Hold Current`: commands the leaders to hold their current pose.
- `Release Servos`: releases active servo holding.
- `Guarded Align`: aligns the leaders with limit checks.
- `Cancel Align`: stops an in-progress alignment.

## Mapper

- `Check Ports`: checks the configured SO-101 serial ports.
- `Use Stable Links`: switches to stable serial paths when available.

## Tool profile

- `Left tool` and `Right tool`: choose the instrument profile used for each PSM. At present, only the large needle driver profile is implemented; other tools are UI placeholders for future work.
- `Apply Profile`: applies the selected profiles to the mapping.
- `Reset Profile`: restores default large needle driver profiles.
