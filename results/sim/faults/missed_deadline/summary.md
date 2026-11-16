# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| missed_deadline | control loop: every tick takes 40 ms | freshness (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 60 ms | 71.8 | 31.0 | 40.4 | 38.88 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## missed_deadline

- Injected: control loop: every tick takes 40 ms, t = 13.0-13.2 s
- Monitors fired: freshness (right+left, first at 13.02 s)
- Supervisor: right BACKUP_HOLD @ 13.02; right RECOVERY @ 13.78; right NOMINAL @ 13.8; left BACKUP_HOLD @ 13.02; left RECOVERY @ 13.78; left NOMINAL @ 13.8
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 38.88 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-16 15:53)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 38.88 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 2.0 mm (to the task goal: right 1.7 / left 2.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.0 mm, left 2.2 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.8 | 46 |
| shaft - shaft (surface) | 31.0 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 116.8 |
| frame back | 109.4 | 57.7 |
| frame right | 109.0 | 70.4 |
| frame left | 135.2 | 120.4 |
| load cells +x | 119.8 | 99.2 |
| load cells -x | 104.4 | 44.4 |
| load cells +y | 104.2 | 51.1 |
| load cells -y | 132.0 | 81.8 |
| camera pole | 119.3 | 103.0 |
| camera | 264.3 | 281.8 |
| depth limit | 100.0 | 40.4 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 14:
  - t = 13.02 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 13.78 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.8 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 13.02 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 13.78 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.8 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 17.44 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 17.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 17.8 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 22.9 s, left: DEGRADED -> NOMINAL (clear)
  - t = 22.92 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 23.56 s, left: DEGRADED -> NOMINAL (clear)
  - t = 23.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 23.9 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: freshness: first at t = 13.02 s, 7 ticks
  - left: freshness: first at t = 13.02 s, 7 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4542; late control ticks: 7.
- Controller replies read: {'right': 2271, 'left': 2271}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.