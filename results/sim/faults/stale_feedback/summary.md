# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| stale_feedback | left (gripper): state feedback frozen | feedback (left) | BACKUP_HOLD, NOMINAL, RECOVERY | 80 ms | 72.0 | 31.1 | 40.6 | 41.42 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## stale_feedback

- Injected: left (gripper): state feedback frozen, t = 9.0-11.9 s
- Monitors fired: feedback (left, first at 9.08 s)
- Supervisor: left BACKUP_HOLD @ 9.08; left RECOVERY @ 12.4; left NOMINAL @ 12.42
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 41.42 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-16 15:51)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 41.42 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.9 mm, left 1.5 mm (to the task goal: right 1.9 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.1 mm, left 2.0 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.0 | 46 |
| shaft - shaft (surface) | 31.1 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 117.0 |
| frame back | 110.2 | 58.0 |
| frame right | 109.0 | 70.4 |
| frame left | 135.8 | 120.4 |
| load cells +x | 120.5 | 99.3 |
| load cells -x | 104.4 | 44.6 |
| load cells +y | 105.0 | 51.3 |
| load cells -y | 132.6 | 81.3 |
| camera pole | 119.3 | 103.0 |
| camera | 263.9 | 281.8 |
| depth limit | 100.0 | 40.6 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 13:
  - t = 9.08 s, left: NOMINAL -> BACKUP_HOLD (feedback (feedback stale))
  - t = 12.4 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 12.42 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 19.88 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 19.92 s, left: DEGRADED -> NOMINAL (clear)
  - t = 20.16 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 20.36 s, left: DEGRADED -> NOMINAL (clear)
  - t = 20.38 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 25.46 s, left: DEGRADED -> NOMINAL (clear)
  - t = 25.5 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 26.1 s, left: DEGRADED -> NOMINAL (clear)
  - t = 26.28 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 26.42 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - left: feedback: first at t = 9.08 s, 141 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4709; late control ticks: 0.
- Controller replies read: {'right': 2438, 'left': 2271}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.