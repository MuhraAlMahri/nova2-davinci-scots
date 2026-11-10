# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| none (nominal) | - | - | NOMINAL throughout | - | 71.0 | 30.5 | 85.0 | 29.36 s | yes |
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 800 ms | 49.7 | 29.5 | 24.0 | 55.52 s | yes |
| stale_feedback | left (gripper): state feedback frozen | feedback (left) | BACKUP_HOLD, NOMINAL, RECOVERY | 60 ms | 71.0 | 31.5 | 85.0 | 31.82 s | yes |
| slow_tracking | left (gripper): tracks at 50 % of the commanded speed | schedule (left) | DEGRADED, NOMINAL | 4500 ms | 66.8 | 30.0 | 85.0 | 31.44 s | yes |
| missed_deadline | control loop: every tick takes 40 ms | freshness (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 40 ms | 71.0 | 30.5 | 85.0 | 30.1 s | yes |
| arms_converge | right (knife): operator command at full speed toward the other tip; left (gripper): operator command at full speed toward the other tip | tip_separation (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 920 ms | 51.1 | 30.1 | 85.0 | 31.92 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.2-18 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 21.6-26.4 s
- Monitors fired: schedule (right, first at 2.0 s), tip_separation (right+left, first at 22.92 s)
- SCOTS filter first changed a command at 7.3 s (right); 9.1 % of the commands changed over the run
- Supervisor: right DEGRADED @ 2; right BACKUP_HOLD @ 22.92; right RECOVERY @ 23.44; right NOMINAL @ 23.46; right DEGRADED @ 23.46; right BACKUP_HOLD @ 23.58; +44 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 55.52 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## stale_feedback

- Injected: left (gripper): state feedback frozen, t = 12-13.92 s
- Monitors fired: feedback (left, first at 12.06 s)
- Supervisor: left BACKUP_HOLD @ 12.06; left RECOVERY @ 14.42; left NOMINAL @ 14.44
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 31.82 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## slow_tracking

- Injected: left (gripper): tracks at 50 % of the commanded speed, t = 9-19.92 s
- Monitors fired: schedule (left, first at 13.5 s)
- Supervisor: left DEGRADED @ 13.5; left NOMINAL @ 20.48
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 31.44 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## missed_deadline

- Injected: control loop: every tick takes 40 ms, t = 15-15.192 s
- Monitors fired: freshness (right+left, first at 15.04 s)
- Supervisor: right BACKUP_HOLD @ 15.04; right RECOVERY @ 15.72; right NOMINAL @ 15.74; left BACKUP_HOLD @ 15.04; left RECOVERY @ 15.72; left NOMINAL @ 15.74
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 30.1 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## arms_converge

- Injected: right (knife): operator command at full speed toward the other tip, t = 16.08-18.96 s
- Injected: left (gripper): operator command at full speed toward the other tip, t = 16.08-18.96 s
- Monitors fired: tip_separation (right+left, first at 17.0 s)
- Supervisor: right BACKUP_HOLD @ 17; right RECOVERY @ 17.52; right NOMINAL @ 17.54; right BACKUP_HOLD @ 17.64; right RECOVERY @ 18.16; right NOMINAL @ 18.18; +18 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 31.92 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

