# Simulation: task swap (2026-11-16 14:28)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 36 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 47.76 s** (both tips settled within 4.3 mm of the plan's end); plan 49.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 1.6 mm (to the task goal: right 90.8 / left 114.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.5 mm, left 5.0 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.8 | 46 |
| shaft - shaft (surface) | 31.6 | 20 |
| shaft - camera pole | 98.4 | 20 |
| shaft - camera | 113.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.9 | 116.6 |
| frame back | 108.6 | 56.8 |
| frame right | 108.6 | 71.0 |
| frame left | 133.9 | 120.8 |
| load cells +x | 103.4 | 75.1 |
| load cells -x | 96.0 | 34.6 |
| load cells +y | 93.7 | 33.5 |
| load cells -y | 134.1 | 77.1 |
| camera pole | 116.9 | 101.8 |
| camera | 263.6 | 280.4 |
| depth limit | 89.6 | 29.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 3.22 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 7.36 s, left: DEGRADED -> NOMINAL (clear)
  - t = 15.78 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 19.9 s, left: DEGRADED -> NOMINAL (clear)
  - t = 28.28 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 32.42 s, left: DEGRADED -> NOMINAL (clear)
  - t = 40.8 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 44.84 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 6102; late control ticks: 0.
- Controller replies read: {'right': 3101, 'left': 3000}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
