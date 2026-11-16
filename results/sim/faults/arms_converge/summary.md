# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| arms_converge | right (knife): operator command at full speed toward the other tip; left (gripper): operator command at full speed toward the other tip | tip_separation (right+left), schedule (left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 980 ms | 51.5 | 30.9 | 40.5 | 44.22 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## arms_converge

- Injected: right (knife): operator command at full speed toward the other tip, t = 10.8-16.2 s
- Injected: left (gripper): operator command at full speed toward the other tip, t = 10.8-16.2 s
- Monitors fired: tip_separation (right+left, first at 11.78 s), schedule (left, first at 12.46 s)
- Supervisor: right BACKUP_HOLD @ 11.78; right RECOVERY @ 12.3; right NOMINAL @ 12.32; right BACKUP_HOLD @ 12.5; right RECOVERY @ 13.02; right NOMINAL @ 13.04; +51 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 44.22 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-16 15:54)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 44.22 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 1.4 mm (to the task goal: right 1.1 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.8 mm, left 13.3 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.5 | 46 |
| shaft - shaft (surface) | 30.9 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 116.9 |
| frame back | 109.6 | 57.9 |
| frame right | 109.0 | 70.6 |
| frame left | 135.4 | 120.4 |
| load cells +x | 120.3 | 99.2 |
| load cells -x | 104.4 | 44.5 |
| load cells +y | 104.5 | 51.2 |
| load cells -y | 132.9 | 81.7 |
| camera pole | 118.2 | 103.0 |
| camera | 264.0 | 281.8 |
| depth limit | 100.0 | 40.5 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 65:
  - t = 11.78 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 12.3 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 12.32 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 12.5 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 13.02 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.04 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 13.18 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 13.7 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.72 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 13.74 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 14.26 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.28 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 14.36 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 14.88 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.9 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 14.92 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 15.44 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 15.46 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 15.56 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 16.1 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.12 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 16.18 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 16.7 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.72 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 11.78 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 12.3 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 12.32 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 12.46 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 12.5 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 13.02 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.04 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 13.04 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 13.18 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 13.7 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.72 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 13.72 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 13.74 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 14.26 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.28 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 14.28 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 14.36 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 14.88 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.9 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 14.9 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 14.92 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 15.44 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 15.46 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 15.46 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 15.56 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 16.1 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.12 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 16.12 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 16.18 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 16.7 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.72 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 16.72 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 16.86 s, left: DEGRADED -> NOMINAL (clear)
  - t = 22.18 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 22.36 s, left: DEGRADED -> NOMINAL (clear)
  - t = 22.4 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 27.54 s, left: DEGRADED -> NOMINAL (clear)
  - t = 27.58 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 28.2 s, left: DEGRADED -> NOMINAL (clear)
  - t = 28.36 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 28.54 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: tip_separation: first at t = 11.78 s, 8 ticks
  - left: tip_separation: first at t = 11.78 s, 8 ticks
  - left: schedule: first at t = 12.46 s, 220 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4688; late control ticks: 0.
- Controller replies read: {'right': 2344, 'left': 2344}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.