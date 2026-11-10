# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| slow_tracking | left (gripper): tracks at 50 % of the commanded speed | schedule (left) | DEGRADED, NOMINAL | 4500 ms | 66.8 | 30.0 | 85.0 | 31.44 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## slow_tracking

- Injected: left (gripper): tracks at 50 % of the commanded speed, t = 9-19.92 s
- Monitors fired: schedule (left, first at 13.5 s)
- Supervisor: left DEGRADED @ 13.5; left NOMINAL @ 20.48
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 31.44 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-10 20:55)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 31.44 s** (both tips settled within 4.3 mm of the plan's end); plan 12.5 s, run x2.4 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 3.3 mm (to the task goal: right 9.8 / left 10.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.8 mm, left 16.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 66.8 | 46 |
| shaft - shaft (surface) | 30.0 | 20 |
| shaft - camera pole | 138.6 | 20 |
| shaft - camera | 54.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 180.6 | 137.2 |
| frame back | 120.8 | 122.6 |
| frame right | 128.2 | 122.4 |
| frame left | 131.6 | 128.2 |
| load cells +x | 99.0 | 91.4 |
| load cells -x | 94.9 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 128.8 | 93.0 |
| camera pole | 138.0 | 145.6 |
| camera | 128.1 | 130.9 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 2:
  - t = 13.5 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 20.48 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - left: schedule: first at t = 13.5 s, 349 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3464; late control ticks: 0.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.