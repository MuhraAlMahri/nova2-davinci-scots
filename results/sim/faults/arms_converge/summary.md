# Fault injection: task (a) side swap (fake Nova 2 controllers (dry run, real-time ServoJ stream))

| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| arms_converge | right (knife): operator command at full speed toward the other tip; left (gripper): operator command at full speed toward the other tip | tip_separation (right+left) | BACKUP_HOLD, NOMINAL, RECOVERY | 920 ms | 51.1 | 30.1 | 85.0 | 31.92 s | yes |

Distances in mm, minimum over the run. Limits: tip-tip >= 46 (R_sep + both tip errors), shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= 20, tip to every real keep-out > 0. Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.

## arms_converge

- Injected: right (knife): operator command at full speed toward the other tip, t = 16.08-18.96 s
- Injected: left (gripper): operator command at full speed toward the other tip, t = 16.08-18.96 s
- Monitors fired: tip_separation (right+left, first at 17.0 s)
- Supervisor: right BACKUP_HOLD @ 17; right RECOVERY @ 17.52; right NOMINAL @ 17.54; right BACKUP_HOLD @ 17.64; right RECOVERY @ 18.16; right NOMINAL @ 18.18; +18 more
- End: modes {'right': 'NOMINAL', 'left': 'NOMINAL'} (recovered), tip speed {'right': 0.0, 'left': 0.0} mm/s, task finished at 31.92 s
- Checks: tips_apart ok, shafts_apart ok, out_of_keepouts ok, at_rest ok, no_retract_pending ok, no_error ok


# Simulation: task swap (2026-11-10 20:56)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 31.92 s** (both tips settled within 4.3 mm of the plan's end); plan 12.5 s, run x2.4 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 2.4 mm (to the task goal: right 9.9 / left 11.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.8 mm, left 10.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.1 | 46 |
| shaft - shaft (surface) | 30.1 | 20 |
| shaft - camera pole | 138.8 | 20 |
| shaft - camera | 54.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 172.7 | 136.0 |
| frame back | 120.8 | 122.6 |
| frame right | 128.2 | 122.4 |
| frame left | 131.6 | 128.2 |
| load cells +x | 98.9 | 91.4 |
| load cells -x | 92.0 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 121.5 | 92.0 |
| camera pole | 138.2 | 145.6 |
| camera | 128.1 | 130.9 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 24:
  - t = 17.0 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 17.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 17.54 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 17.64 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 18.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 18.24 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 18.76 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.78 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 18.8 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 19.32 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 19.34 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 17.0 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 17.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 17.54 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 17.64 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 18.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 18.24 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 18.76 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.78 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 18.8 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 19 mm/s))
  - t = 19.32 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 19.34 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: tip_separation: first at t = 17.0 s, 4 ticks
  - left: tip_separation: first at t = 17.0 s, 4 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3290; late control ticks: 0.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.