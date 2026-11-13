# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| arms_converge | right (knife): operator command at full speed toward the other tip; left (gripper): operator command at full speed toward the other tip | tip_separation (right+left), schedule (left) | BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY | 940 ms | 52.0 | 31.1 | 30.9 | 44.32 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## arms_converge

- Injected: right (knife): operator command at full speed toward the other tip, t = 10.8-16.2 s
- Injected: left (gripper): operator command at full speed toward the other tip, t = 10.8-16.2 s
- Monitors fired: tip_separation (right+left, first at 11.74 s), schedule (left, first at 12.46 s)
- Supervisor: right BACKUP_HOLD @ 11.74; right RECOVERY @ 12.26; right NOMINAL @ 12.28; right BACKUP_HOLD @ 12.48; right RECOVERY @ 13; right NOMINAL @ 13.02; +51 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 44.32 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-13 17:56)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 44.32 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.5 mm, left 1.9 mm (to the task goal: right 1.5 / left 1.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.1 mm, left 13.6 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 52.0 | 46 |
| shaft - shaft (surface) | 31.1 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 114.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 117.1 |
| frame back | 109.8 | 57.9 |
| frame right | 109.0 | 70.9 |
| frame left | 135.6 | 120.4 |
| load cells +x | 104.1 | 75.9 |
| load cells -x | 96.4 | 35.5 |
| load cells +y | 94.6 | 34.9 |
| load cells -y | 131.3 | 77.9 |
| camera pole | 118.8 | 103.0 |
| camera | 264.8 | 281.7 |
| depth limit | 90.0 | 30.9 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 59:
  - t = 11.74 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 12.26 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 12.28 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 12.48 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 22 mm/s))
  - t = 13.0 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.02 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 13.1 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 13.62 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.64 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 13.8 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 14.32 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.34 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 14.42 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 14.94 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.96 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 15.08 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 15.6 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 15.62 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 15.64 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 16.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 16.28 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 16.8 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.82 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 11.74 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 12.26 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 12.28 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 12.46 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 12.48 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 22 mm/s))
  - t = 13.0 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.02 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 13.04 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 13.1 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 13.62 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.64 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 13.64 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 13.8 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 14.32 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.34 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 14.34 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 14.42 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 14.94 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.96 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 14.96 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 15.08 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 15.6 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 15.62 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 15.62 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 15.64 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 26 mm/s))
  - t = 16.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 16.18 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 16.28 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 17 mm/s))
  - t = 16.8 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.82 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 16.82 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 17.0 s, left: DEGRADED -> NOMINAL (clear)
  - t = 18.68 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 33.18 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: tip_separation: first at t = 11.74 s, 8 ticks
  - left: tip_separation: first at t = 11.74 s, 8 ticks
  - left: schedule: first at t = 12.46 s, 200 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4554; late control ticks: 0.
- Controller replies read: {'right': 2277, 'left': 2277}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.