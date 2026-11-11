# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| none (nominal) | - | - | NOMINAL throughout | - | 70.7 | 35.2 | 85.0 | 44.52 s | yes |
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 1263 ms | 49.9 | 34.7 | 24.2 | 80.7 s | yes |
| stale_feedback | left (gripper): state feedback frozen | feedback (left) | BACKUP_HOLD, NOMINAL, RECOVERY | 69 ms | 70.7 | 35.6 | 85.0 | 47.74 s | yes |
| slow_tracking | left (gripper): tracks at 50 % of the commanded speed | nothing | no change | - | 68.6 | 35.3 | 85.0 | 44.4 s | yes |
| missed_deadline | control loop: every tick takes 40 ms | freshness (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 47 ms | 70.7 | 35.3 | 85.0 | 45.22 s | yes |
| arms_converge | right (knife): operator command at full speed toward the other tip; left (gripper): operator command at full speed toward the other tip | tip_separation (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 959 ms | 50.8 | 35.5 | 85.0 | 48.18 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.7-25.5 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 30.5-37.3 s
- Monitors fired: schedule (right, first at 2.96 s), tip_separation (right+left, first at 31.92 s)
- SCOTS filter first changed a command at 10.6 s (right); 8.8 % of the commands changed over the run
- Supervisor: right DEGRADED @ 2.96; right BACKUP_HOLD @ 31.92; right RECOVERY @ 32.46; right NOMINAL @ 32.48; right DEGRADED @ 32.48; right BACKUP_HOLD @ 32.58; +65 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 80.7 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## stale_feedback

- Injected: left (gripper): state feedback frozen, t = 17.0-19.7 s
- Monitors fired: feedback (left, first at 17.04 s)
- Supervisor: left BACKUP_HOLD @ 17.04; left RECOVERY @ 20.2; left NOMINAL @ 20.22
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 47.74 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## slow_tracking

- Injected: left (gripper): tracks at 50 % of the commanded speed, t = 12.7-28.2 s
- Monitors fired: none
- Supervisor: none
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 44.4 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## missed_deadline

- Injected: control loop: every tick takes 40 ms, t = 21.2-21.5 s
- Monitors fired: freshness (right+left, first at 21.26 s)
- Supervisor: right BACKUP_HOLD @ 21.26; right RECOVERY @ 22.02; right NOMINAL @ 22.04; left BACKUP_HOLD @ 21.26; left RECOVERY @ 22.02; left NOMINAL @ 22.04
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 45.22 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

## arms_converge

- Injected: right (knife): operator command at full speed toward the other tip, t = 22.7-26.8 s
- Injected: left (gripper): operator command at full speed toward the other tip, t = 22.7-26.8 s
- Monitors fired: tip_separation (right+left, first at 23.7 s)
- Supervisor: right BACKUP_HOLD @ 23.7; right RECOVERY @ 24.22; right NOMINAL @ 24.24; right BACKUP_HOLD @ 24.34; right RECOVERY @ 24.86; right NOMINAL @ 24.88; +30 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 48.18 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok

