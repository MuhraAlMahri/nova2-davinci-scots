# Simulation: task swap (2026-11-16 17:09)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 36 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 47.68 s** (both tips settled within 4.3 mm of the plan's end); plan 49.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.0 mm, left 1.3 mm (to the task goal: right 90.8 / left 115.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.1 mm, left 5.4 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.4 | 46 |
| shaft - shaft (surface) | 31.5 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 103.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.3 | 116.9 |
| frame back | 108.6 | 57.2 |
| frame right | 108.6 | 71.2 |
| frame left | 133.9 | 120.3 |
| load cells +x | 118.9 | 99.0 |
| load cells -x | 103.9 | 43.3 |
| load cells +y | 103.6 | 50.8 |
| load cells -y | 132.4 | 81.3 |
| camera pole | 117.8 | 102.2 |
| camera | 263.3 | 281.5 |
| depth limit | 99.6 | 39.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 4.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 6.02 s, left: DEGRADED -> NOMINAL (clear)
  - t = 17.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 18.98 s, left: DEGRADED -> NOMINAL (clear)
  - t = 29.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 30.98 s, left: DEGRADED -> NOMINAL (clear)
  - t = 42.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 43.98 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5202; late control ticks: 0.
- Controller replies read: {'right': 2601, 'left': 2601}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
