# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 1320 ms | 51.9 | 31.1 | 24.4 | 72.0 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.8-19.8 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 23.4-32.4 s
- Monitors fired: schedule (right, first at 3.12 s), tip_separation (right+left, first at 25.92 s)
- SCOTS filter first changed a command at 11.9 s (right); 5.1 % of the commands changed over the run
- Supervisor: right DEGRADED @ 3.12; right BACKUP_HOLD @ 25.92; right RECOVERY @ 26.44; right NOMINAL @ 26.46; right DEGRADED @ 26.46; right BACKUP_HOLD @ 26.64; +65 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 72.0 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-16 11:23)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 72.0 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.0 mm, left 1.7 mm (to the task goal: right 1.0 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 97.6 mm, left 7.7 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.9 | 46 |
| shaft - shaft (surface) | 31.1 | 20 |
| shaft - camera pole | 96.9 | 20 |
| shaft - camera | 114.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 98.4 | 117.3 |
| frame back | 74.0 | 57.8 |
| frame right | 86.7 | 70.9 |
| frame left | 114.4 | 120.4 |
| load cells +x | 62.7 | 76.1 |
| load cells -x | 39.7 | 35.3 |
| load cells +y | 35.2 | 34.3 |
| load cells -y | 56.6 | 77.9 |
| camera pole | 118.4 | 99.8 |
| camera | 264.5 | 281.7 |
| depth limit | 24.4 | 30.3 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 78:
  - t = 3.12 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 25.92 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 26.44 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.46 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 26.46 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 26.64 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 27.18 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 27.32 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.84 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.86 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 27.86 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 28.0 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 28.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 28.54 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 28.54 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 28.7 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 29.22 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.24 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 29.24 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 29.36 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 29.88 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.9 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 29.9 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 30.02 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 30.54 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.56 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 30.56 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 30.66 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 31.18 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.2 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 31.2 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 31.3 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 31.82 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.84 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 31.84 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 31.96 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 32.5 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.52 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 32.52 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 37.6 s, right: DEGRADED -> NOMINAL (clear)
  - t = 25.92 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 26.44 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.46 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 26.64 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 27.32 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.84 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.86 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 28.0 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 28.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 28.54 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 28.7 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 29.22 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.24 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 29.36 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 29.88 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.9 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 30.02 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 30.54 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.56 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 30.66 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 31.18 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.2 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 31.3 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 31.82 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.84 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 31.96 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 13 mm/s))
  - t = 32.5 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.52 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 46.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 46.38 s, left: DEGRADED -> NOMINAL (clear)
  - t = 46.4 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 46.42 s, left: DEGRADED -> NOMINAL (clear)
  - t = 46.86 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.42 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: schedule: first at t = 3.12 s, 1724 ticks
  - right: tip_separation: first at t = 25.92 s, 10 ticks
  - left: tip_separation: first at t = 25.92 s, 10 ticks
- SCOTS filter changed 5.1 % of the nominal commands.
- ServoJ commands streamed: 7442; late control ticks: 0.
- Controller replies read: {'right': 3721, 'left': 3721}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.