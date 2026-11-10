# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| missed_deadline | control loop: every tick takes 40 ms | freshness (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 40 ms | 71.0 | 30.5 | 85.0 | 30.1 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## missed_deadline

- Injected: control loop: every tick takes 40 ms, t = 15-15.192 s
- Monitors fired: freshness (right+left, first at 15.04 s)
- Supervisor: right BACKUP_HOLD @ 15.04; right RECOVERY @ 15.72; right NOMINAL @ 15.74; left BACKUP_HOLD @ 15.04; left RECOVERY @ 15.72; left NOMINAL @ 15.74
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 30.1 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-10 20:55)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 30.1 s** (both tips settled within 4.3 mm of the plan's end); plan 12.5 s, run x2.4 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 2.6 mm (to the task goal: right 9.8 / left 10.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.8 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.0 | 46 |
| shaft - shaft (surface) | 30.5 | 20 |
| shaft - camera pole | 138.6 | 20 |
| shaft - camera | 54.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 180.6 | 136.0 |
| frame back | 120.8 | 122.6 |
| frame right | 128.2 | 122.3 |
| frame left | 131.6 | 128.2 |
| load cells +x | 99.0 | 91.4 |
| load cells -x | 94.9 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 128.8 | 92.0 |
| camera pole | 138.0 | 145.6 |
| camera | 128.1 | 130.9 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 6:
  - t = 15.04 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 15.72 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 15.74 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 15.04 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 15.72 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 15.74 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: freshness: first at t = 15.04 s, 5 ticks
  - left: freshness: first at t = 15.04 s, 5 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3254; late control ticks: 5.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.