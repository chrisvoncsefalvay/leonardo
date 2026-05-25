# Using two SO-101 leaders

LeOnardo is designed for a left SO-101 leader and a right SO-101 leader.

## Serial ports

Configure ports in `configs/so101_dvrk_mapping.yaml`:

```yaml
teleoperation:
  leader_type: bi_so_leader
  left_so101:
    id: left_leader
    port: /dev/serial/by-id/left-so101
  right_so101:
    id: right_leader
    port: /dev/serial/by-id/right-so101
```

Persistent `/dev/serial/by-id/...` names are preferred over `/dev/ttyACM*`.

## Recommended startup flow

1. Set `Active side` to `both`.
2. Confirm `Open scene on start` and `Play timeline` are enabled.
3. Click `Monitor Leader`.
4. Move both leaders and check that the LeOnardo status updates.
5. Click `Start Held`.
6. Release held servos only after the PSMs and leaders are aligned.

## Per-side manual DOF

![Manual DOF split by left and right controller](images/manual-dof-panel.png)

The Manual DOF section has separate `Left controller` and `Right controller` groups. Tune each side independently:

- `Tool yaw`: independent LND yaw target.
- `Base pitch trim`: additive pitch compensation if an instrument appears too flat after connection.
- `PSM Y shift`: non-accumulating scene translation for that PSM.
