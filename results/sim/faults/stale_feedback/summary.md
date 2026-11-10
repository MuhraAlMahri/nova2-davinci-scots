# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| stale_feedback | left (gripper): state feedback frozen | feedback (left) | BACKUP_HOLD, NOMINAL, RECOVERY | 60 ms | 71.0 | 31.5 | 85.0 | 31.82 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## stale_feedback

- Injected: left (gripper): state feedback frozen, t = 12-13.92 s
- Monitors fired: feedback (left, first at 12.06 s)
- Supervisor: left BACKUP_HOLD @ 12.06; left RECOVERY @ 14.42; left NOMINAL @ 14.44
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 31.82 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-10 20:54)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 31.82 s** (both tips settled within 4.3 mm of the plan's end); plan 12.5 s, run x2.4 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.8 mm, left 2.0 mm (to the task goal: right 8.5 / left 12.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.9 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.0 | 46 |
| shaft - shaft (surface) | 31.5 | 20 |
| shaft - camera pole | 137.3 | 20 |
| shaft - camera | 54.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 180.6 | 136.0 |
| frame back | 120.7 | 122.6 |
| frame right | 128.2 | 122.2 |
| frame left | 131.2 | 128.2 |
| load cells +x | 99.4 | 91.4 |
| load cells -x | 94.9 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 128.8 | 92.0 |
| camera pole | 136.7 | 145.6 |
| camera | 127.9 | 130.9 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 3:
  - t = 12.06 s, left: NOMINAL -> BACKUP_HOLD (feedback (feedback stale))
  - t = 14.42 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 14.44 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 1:
  - left: feedback: first at t = 12.06 s, 93 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3373; late control ticks: 0.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.