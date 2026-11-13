# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| unsafe_command | right (knife): operator command at full speed into the sponge; right (knife): operator command at full speed toward the other tip | SCOTS filter (right), schedule (right), tip_separation (right+left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 1320 ms | 52.2 | 31.2 | 24.0 | 72.06 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## unsafe_command

- Injected: right (knife): operator command at full speed into the sponge, t = 1.8-19.8 s
- Injected: right (knife): operator command at full speed toward the other tip, t = 23.4-32.4 s
- Monitors fired: schedule (right, first at 3.12 s), tip_separation (right+left, first at 26.0 s)
- SCOTS filter first changed a command at 12.3 s (right); 5.0 % of the commands changed over the run
- Supervisor: right DEGRADED @ 3.12; right BACKUP_HOLD @ 26; right RECOVERY @ 26.52; right NOMINAL @ 26.54; right DEGRADED @ 26.54; right BACKUP_HOLD @ 26.74; +65 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 72.06 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-13 17:52)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 72.06 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 1.6 mm (to the task goal: right 1.6 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 97.8 mm, left 7.7 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 52.2 | 46 |
| shaft - shaft (surface) | 31.2 | 20 |
| shaft - camera pole | 96.9 | 20 |
| shaft - camera | 114.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 98.1 | 117.3 |
| frame back | 73.7 | 58.2 |
| frame right | 86.0 | 71.1 |
| frame left | 114.4 | 120.4 |
| load cells +x | 62.6 | 76.0 |
| load cells -x | 39.4 | 35.7 |
| load cells +y | 35.2 | 35.0 |
| load cells -y | 56.2 | 77.9 |
| camera pole | 118.7 | 99.9 |
| camera | 264.6 | 281.7 |
| depth limit | 24.0 | 31.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 80:
  - t = 3.12 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 26.0 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 26.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.54 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 26.54 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 26.74 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.26 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.28 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 27.28 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 27.44 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.96 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.98 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 27.98 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 28.12 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 28.64 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 28.66 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 28.66 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 28.8 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 29.32 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.34 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 29.34 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 29.48 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 30.0 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.02 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 30.02 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 30.14 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 30.66 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.68 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 30.68 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 30.78 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 31.3 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.32 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 31.32 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 31.34 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 23 mm/s))
  - t = 31.86 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.88 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 31.88 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 31.92 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 23 mm/s))
  - t = 32.46 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.48 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 32.48 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 37.88 s, right: DEGRADED -> NOMINAL (clear)
  - t = 26.0 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 26.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.54 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 26.74 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.26 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.28 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 27.44 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 27.96 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.98 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 28.12 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 28.64 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 28.66 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 28.8 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 29.32 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.34 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 29.48 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 30.0 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.02 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 30.14 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 30.66 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 30.68 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 30.78 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 31.3 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.32 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 31.34 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 23 mm/s))
  - t = 31.86 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 31.88 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 31.92 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 23 mm/s))
  - t = 32.46 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 32.48 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 46.48 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 46.54 s, left: DEGRADED -> NOMINAL (clear)
  - t = 46.56 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 46.66 s, left: DEGRADED -> NOMINAL (clear)
  - t = 47.06 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.58 s, left: DEGRADED -> NOMINAL (clear)
  - t = 62.0 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 62.22 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: schedule: first at t = 3.12 s, 1738 ticks
  - right: tip_separation: first at t = 26.0 s, 10 ticks
  - left: tip_separation: first at t = 26.0 s, 10 ticks
- SCOTS filter changed 5.0 % of the nominal commands.
- ServoJ commands streamed: 7308; late control ticks: 0.
- Controller replies read: {'right': 3654, 'left': 3654}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.