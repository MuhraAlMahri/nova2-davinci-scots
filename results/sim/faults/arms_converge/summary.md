# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| arms_converge | right (knife): operator command at full speed toward the other tip; left (gripper): operator command at full speed toward the other tip | tip_separation (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 959 ms | 50.8 | 35.5 | 85.0 | 48.18 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## arms_converge

- Injected: right (knife): operator command at full speed toward the other tip, t = 22.7-26.8 s
- Injected: left (gripper): operator command at full speed toward the other tip, t = 22.7-26.8 s
- Monitors fired: tip_separation (right+left, first at 23.7 s)
- Supervisor: right BACKUP_HOLD @ 23.7; right RECOVERY @ 24.22; right NOMINAL @ 24.24; right BACKUP_HOLD @ 24.34; right RECOVERY @ 24.86; right NOMINAL @ 24.88; +30 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 48.18 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-11 11:46)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 48.18 s** (both tips settled within 4.3 mm of the plan's end); plan 13.5 s, run x3.39 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 1.4 mm (to the task goal: right 1.3 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.0 mm, left 11.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 50.8 | 46 |
| shaft - shaft (surface) | 35.5 | 20 |
| shaft - camera pole | 136.8 | 20 |
| shaft - camera | 39.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 172.6 | 136.1 |
| frame back | 120.5 | 122.6 |
| frame right | 128.2 | 122.6 |
| frame left | 128.6 | 128.2 |
| load cells +x | 98.7 | 91.3 |
| load cells -x | 92.0 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 121.4 | 92.0 |
| camera pole | 139.0 | 172.5 |
| camera | 128.3 | 142.6 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 36:
  - t = 23.7 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 24.22 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.24 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 24.34 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 24.86 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.88 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 24.94 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 25.46 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 25.48 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 25.5 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 26.02 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.04 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 26.06 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 26.58 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.6 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 26.62 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 27.14 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.16 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 23.7 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 24.22 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.24 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 24.34 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 24.86 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.88 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 24.94 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 25.46 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 25.48 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 25.5 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 26.02 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.04 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 26.06 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 26.58 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.6 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 26.62 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 27.14 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 27.16 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: tip_separation: first at t = 23.7 s, 6 ticks
  - left: tip_separation: first at t = 23.7 s, 6 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4878; late control ticks: 0.
- Controller replies read: {'right': 2439, 'left': 2439}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.