# Troubleshooting

## The LeOnardo pane does not appear

Confirm Isaac Sim was launched with:

```bash
--ext-folder /path/to/LeOnardo/exts --enable com.chrisvoncsefalvay.leonardo
```

Then check `Tools > Robotics > LeOnardo`.

## LeRobot cannot be imported

Install LeRobot into Isaac Sim's Python environment or set:

```bash
export LEONARDO_LEROBOT_SRC=/path/to/lerobot/src
```

## The wrong leader moves a PSM

Use persistent serial names in `configs/so101_dvrk_mapping.yaml`. Swap `left_so101.port` and `right_so101.port` if the physical leaders are reversed.

## The instrument looks too flat

Use `Manual DOF > Base pitch trim` for the affected controller. Apply the trim, then save the configuration once it feels correct.

## The PSM stops at a boundary

Workspace contact feedback holds the last safe target and sends a recoil command to the leader. Back away from the obstacle and continue with smaller motions.
