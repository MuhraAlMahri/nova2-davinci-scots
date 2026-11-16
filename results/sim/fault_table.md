# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| none (nominal) | - | - | NOMINAL throughout | - | 71.5 | 31.0 | 31.0 | 38.26 s | yes |
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 1320 ms | 51.9 | 31.1 | 24.4 | 72.0 s | yes |
| stale_feedback | left (gripper): state feedback frozen | feedback (left) | BACKUP_HOLD, NOMINAL, RECOVERY | 80 ms | 72.2 | 31.0 | 31.5 | 41.54 s | yes |
| slow_tracking | left (gripper): tracks at 25 % of the commanded speed | schedule (left) | DEGRADED | 7880 ms | 66.0 | 31.3 | 34.6 | 41.56 s | yes |
| missed_deadline | control loop: every tick takes 40 ms | freshness (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 60 ms | 71.5 | 31.0 | 31.2 | 39.04 s | yes |
| arms_converge | right (knife): operator command at full speed toward the other tip; left (gripper): operator command at full speed toward the other tip | tip_separation (right+left), schedule (left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 980 ms | 51.5 | 31.0 | 30.3 | 43.66 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.8-19.8 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 23.4-32.4 s
- Monitors fired: schedule (right, first at 3.12 s), tip_separation (right+left, first at 25.92 s)
- SCOTS filter first changed a command at 11.9 s (right); 5.1 % of the commands changed over the run
- Supervisor: right DEGRADED @ 3.12; right BACKUP_HOLD @ 25.92; right RECOVERY @ 26.44; right NOMINAL @ 26.46; right DEGRADED @ 26.46; right BACKUP_HOLD @ 26.64; +65 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 72.0 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## stale_feedback

- Injected: left (gripper): state feedback frozen, t = 9.0-11.9 s
- Monitors fired: feedback (left, first at 9.08 s)
- Supervisor: left BACKUP_HOLD @ 9.08; left RECOVERY @ 12.4; left NOMINAL @ 12.42
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 41.54 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## slow_tracking

- Injected: left (gripper): tracks at 25 % of the commanded speed, t = 3.6-25.2 s
- Monitors fired: schedule (left, first at 11.48 s)
- Supervisor: left DEGRADED @ 11.48
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 41.56 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## missed_deadline

- Injected: control loop: every tick takes 40 ms, t = 13.0-13.2 s
- Monitors fired: freshness (right+left, first at 13.02 s)
- Supervisor: right BACKUP_HOLD @ 13.02; right RECOVERY @ 13.78; right NOMINAL @ 13.8; left BACKUP_HOLD @ 13.02; left RECOVERY @ 13.78; left NOMINAL @ 13.8; +1 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 39.04 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## arms_converge

- Injected: right (knife): operator command at full speed toward the other tip, t = 10.8-16.2 s
- Injected: left (gripper): operator command at full speed toward the other tip, t = 10.8-16.2 s
- Monitors fired: tip_separation (right+left, first at 11.78 s), schedule (left, first at 12.46 s)
- Supervisor: right BACKUP_HOLD @ 11.78; right RECOVERY @ 12.3; right NOMINAL @ 12.32; right BACKUP_HOLD @ 12.5; right RECOVERY @ 13.02; right NOMINAL @ 13.04; +51 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 43.66 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

