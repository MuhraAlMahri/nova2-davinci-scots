# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| missed_deadline | control loop: every tick takes 40 ms | freshness (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 47 ms | 70.7 | 35.3 | 85.0 | 45.22 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## missed_deadline

- Injected: control loop: every tick takes 40 ms, t = 21.2-21.5 s
- Monitors fired: freshness (right+left, first at 21.26 s)
- Supervisor: right BACKUP_HOLD @ 21.26; right RECOVERY @ 22.02; right NOMINAL @ 22.04; left BACKUP_HOLD @ 21.26; left RECOVERY @ 22.02; left NOMINAL @ 22.04
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 45.22 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-11 11:45)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 45.22 s** (both tips settled within 4.3 mm of the plan's end); plan 13.5 s, run x3.39 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.7 mm (to the task goal: right 1.2 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.4 mm, left 2.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 70.7 | 46 |
| shaft - shaft (surface) | 35.3 | 20 |
| shaft - camera pole | 137.2 | 20 |
| shaft - camera | 39.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 180.6 | 136.1 |
| frame back | 120.5 | 122.6 |
| frame right | 128.2 | 122.5 |
| frame left | 128.5 | 128.2 |
| load cells +x | 98.6 | 91.3 |
| load cells -x | 94.9 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 128.8 | 92.0 |
| camera pole | 139.3 | 172.3 |
| camera | 128.3 | 142.5 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 6:
  - t = 21.26 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 22.02 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 22.04 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 21.26 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 22.02 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 22.04 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: freshness: first at t = 21.26 s, 7 ticks
  - left: freshness: first at t = 21.26 s, 7 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4836; late control ticks: 7.
- Controller replies read: {'right': 2418, 'left': 2418}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.