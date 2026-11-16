# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| slow_tracking | left (gripper): tracks at 25 % of the commanded speed | schedule (left) | DEGRADED, NOMINAL | 7880 ms | 66.0 | 31.3 | 44.6 | 41.58 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## slow_tracking

- Injected: left (gripper): tracks at 25 % of the commanded speed, t = 3.6-25.2 s
- Monitors fired: schedule (left, first at 11.48 s)
- Supervisor: left DEGRADED @ 11.48; left NOMINAL @ 22; left DEGRADED @ 23.4; left NOMINAL @ 26.54
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 41.58 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-16 15:52)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 41.58 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.2 mm, left 1.8 mm (to the task goal: right 2.2 / left 1.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.4 mm, left 15.5 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 66.0 | 46 |
| shaft - shaft (surface) | 31.3 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 117.0 |
| frame back | 110.3 | 61.6 |
| frame right | 109.0 | 71.0 |
| frame left | 136.1 | 123.6 |
| load cells +x | 120.8 | 103.7 |
| load cells -x | 104.4 | 48.6 |
| load cells +y | 105.1 | 54.8 |
| load cells -y | 132.7 | 82.5 |
| camera pole | 119.3 | 103.0 |
| camera | 264.0 | 281.8 |
| depth limit | 100.0 | 44.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 11.48 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 22.0 s, left: DEGRADED -> NOMINAL (clear)
  - t = 23.4 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 26.54 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - left: schedule: first at t = 11.48 s, 526 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4886; late control ticks: 0.
- Controller replies read: {'right': 2443, 'left': 2443}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.