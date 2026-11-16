# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 1300 ms | 51.8 | 31.2 | 12.6 | 74.02 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.8-19.8 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 23.4-32.4 s
- Monitors fired: schedule (right, first at 3.1 s), tip_separation (right+left, first at 26.58 s)
- SCOTS filter first changed a command at 14.9 s (right); 3.1 % of the commands changed over the run
- Supervisor: right DEGRADED @ 3.1; right BACKUP_HOLD @ 26.58; right RECOVERY @ 27.1; right NOMINAL @ 27.12; right DEGRADED @ 27.12; right BACKUP_HOLD @ 27.26; +58 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 74.02 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-16 15:50)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 74.02 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.5 mm, left 1.1 mm (to the task goal: right 1.5 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 131.5 mm, left 8.1 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.8 | 46 |
| shaft - shaft (surface) | 31.2 | 20 |
| shaft - camera pole | 95.1 | 20 |
| shaft - camera | 100.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 97.6 | 117.2 |
| frame back | 57.3 | 58.2 |
| frame right | 87.0 | 70.7 |
| frame left | 77.6 | 120.4 |
| load cells +x | 53.1 | 99.5 |
| load cells -x | 30.1 | 44.8 |
| load cells +y | 31.4 | 51.5 |
| load cells -y | 46.0 | 81.5 |
| camera pole | 119.3 | 98.6 |
| camera | 263.9 | 279.5 |
| depth limit | 12.6 | 40.8 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 73:
  - t = 3.1 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 26.58 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.1 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.12 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 27.12 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 27.26 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.78 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.8 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 27.8 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 27.92 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 28.44 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 28.46 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 28.46 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 28.6 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 29.12 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.14 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 29.14 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 29.3 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 29.82 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.84 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 29.84 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 30.02 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 30.54 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.56 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 30.56 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 30.74 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 31.26 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.28 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 31.28 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 31.42 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 31.94 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.96 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 31.96 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 32.1 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 32.62 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.64 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 32.64 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 39.64 s, right: DEGRADED -> NOMINAL (clear)
  - t = 26.58 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.1 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.12 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 27.26 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.78 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.8 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 27.92 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 28.44 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 28.46 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 28.6 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 29.12 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.14 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 29.3 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 29.82 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.84 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 30.02 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 30.54 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.56 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 30.74 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 31.26 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.28 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 31.42 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 31.94 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.96 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 32.1 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 32.62 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.64 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 52.36 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 52.42 s, left: DEGRADED -> NOMINAL (clear)
  - t = 52.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 57.86 s, left: DEGRADED -> NOMINAL (clear)
  - t = 57.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 58.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 58.78 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 58.92 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: schedule: first at t = 3.1 s, 1827 ticks
  - right: tip_separation: first at t = 26.58 s, 9 ticks
  - left: tip_separation: first at t = 26.58 s, 9 ticks
- SCOTS filter changed 3.1 % of the nominal commands.
- ServoJ commands streamed: 7702; late control ticks: 0.
- Controller replies read: {'right': 3851, 'left': 3851}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.