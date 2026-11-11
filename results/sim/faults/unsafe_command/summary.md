# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 1263 ms | 49.9 | 34.7 | 24.2 | 80.7 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.7-25.5 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 30.5-37.3 s
- Monitors fired: schedule (right, first at 2.96 s), tip_separation (right+left, first at 31.92 s)
- SCOTS filter first changed a command at 10.6 s (right); 8.8 % of the commands changed over the run
- Supervisor: right DEGRADED @ 2.96; right BACKUP_HOLD @ 31.92; right RECOVERY @ 32.46; right NOMINAL @ 32.48; right DEGRADED @ 32.48; right BACKUP_HOLD @ 32.58; +65 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 80.7 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-11 11:42)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 80.7 s** (both tips settled within 4.3 mm of the plan's end); plan 13.5 s, run x3.39 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 1.5 mm (to the task goal: right 2.4 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 79.1 mm, left 2.3 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 49.9 | 46 |
| shaft - shaft (surface) | 34.7 | 20 |
| shaft - camera pole | 136.7 | 20 |
| shaft - camera | 39.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 111.4 | 136.3 |
| frame back | 88.4 | 122.6 |
| frame right | 95.6 | 122.4 |
| frame left | 120.2 | 128.2 |
| load cells +x | 62.0 | 91.1 |
| load cells -x | 38.5 | 90.0 |
| load cells +y | 35.8 | 90.0 |
| load cells -y | 57.3 | 92.1 |
| camera pole | 138.9 | 171.8 |
| camera | 130.3 | 142.3 |
| depth limit | 24.2 | 85.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 72:
  - t = 2.96 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 31.92 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 32.46 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.48 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 32.48 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 32.58 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 33.1 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 33.12 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 33.12 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 33.22 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 33.74 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 33.76 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 33.76 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 33.78 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 34.3 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 34.32 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 34.32 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 34.34 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 34.86 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 34.88 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 34.88 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 34.9 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 35.42 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 35.44 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 35.44 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 35.46 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 35.98 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.0 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 36.0 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 36.02 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 36.54 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.56 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 36.56 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 36.58 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 37.1 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 37.12 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 37.12 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 37.14 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 37.66 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 37.68 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 37.68 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 40.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 31.92 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 32.46 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.48 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 32.58 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 33.1 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 33.12 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 33.22 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 33.74 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 33.76 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 33.78 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 34.3 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 34.32 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 34.34 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 34.86 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 34.88 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 34.9 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 35.42 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 35.44 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 35.46 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 35.98 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.0 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 36.02 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 36.54 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.56 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 36.58 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 37.1 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 37.12 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 37.14 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 37.66 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 37.68 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 3:
  - right: schedule: first at t = 2.96 s, 1870 ticks
  - right: tip_separation: first at t = 31.92 s, 10 ticks
  - left: tip_separation: first at t = 31.92 s, 10 ticks
- SCOTS filter changed 8.8 % of the nominal commands.
- ServoJ commands streamed: 7918; late control ticks: 0.
- Controller replies read: {'right': 3959, 'left': 3959}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.