# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 800 ms | 49.7 | 29.5 | 24.0 | 55.52 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.2-18 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 21.6-26.4 s
- Monitors fired: schedule (right, first at 2.0 s), tip_separation (right+left, first at 22.92 s)
- SCOTS filter first changed a command at 7.3 s (right); 9.1 % of the commands changed over the run
- Supervisor: right DEGRADED @ 2; right BACKUP_HOLD @ 22.92; right RECOVERY @ 23.44; right NOMINAL @ 23.46; right DEGRADED @ 23.46; right BACKUP_HOLD @ 23.58; +44 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 55.52 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-10 20:53)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 55.52 s** (both tips settled within 4.3 mm of the plan's end); plan 12.5 s, run x2.4 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.1 mm, left 2.0 mm (to the task goal: right 10.0 / left 12.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 79.4 mm, left 4.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 49.7 | 46 |
| shaft - shaft (surface) | 29.5 | 20 |
| shaft - camera pole | 139.2 | 20 |
| shaft - camera | 54.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 111.0 | 135.5 |
| frame back | 88.5 | 122.6 |
| frame right | 95.4 | 122.2 |
| frame left | 120.1 | 128.2 |
| load cells +x | 61.8 | 91.1 |
| load cells -x | 38.3 | 90.0 |
| load cells +y | 35.8 | 90.0 |
| load cells -y | 56.9 | 91.8 |
| camera pole | 138.6 | 145.6 |
| camera | 129.8 | 130.9 |
| depth limit | 24.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 51:
  - t = 2.0 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 22.92 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 23.44 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 23.46 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 23.46 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 23.58 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 9 mm/s))
  - t = 24.1 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.12 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 24.12 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 24.16 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 24.68 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.7 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 24.7 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 24.72 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 25.24 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 25.26 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 25.26 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 25.28 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 9 mm/s))
  - t = 25.8 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 25.82 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 25.82 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 25.84 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 26.36 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.38 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 26.38 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 26.4 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 26.92 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.94 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 26.94 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 28.68 s, right: DEGRADED -> NOMINAL (clear)
  - t = 22.92 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 23.44 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 23.46 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 23.58 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 9 mm/s))
  - t = 24.1 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.12 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 24.16 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 24.68 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.7 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 24.72 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 25.24 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 25.26 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 25.28 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 9 mm/s))
  - t = 25.8 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 25.82 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 25.84 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 26.36 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.38 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 26.4 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 26.92 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.94 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 3:
  - right: schedule: first at t = 2.0 s, 1334 ticks
  - right: tip_separation: first at t = 22.92 s, 7 ticks
  - left: tip_separation: first at t = 22.92 s, 7 ticks
- SCOTS filter changed 9.1 % of the nominal commands.
- ServoJ commands streamed: 5474; late control ticks: 0.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.