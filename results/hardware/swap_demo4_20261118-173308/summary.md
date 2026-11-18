# Simulation: task swap (2026-11-18 17:34)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 36 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 47.66 s** (both tips settled within 4.3 mm of the plan's end); plan 49.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 0.7 mm (to the task goal: right 91.1 / left 114.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.4 mm, left 5.5 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.6 | 46 |
| shaft - shaft (surface) | 32.2 | 20 |
| shaft - camera pole | 98.6 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.4 | 116.4 |
| frame back | 108.6 | 56.2 |
| frame right | 108.6 | 70.8 |
| frame left | 134.0 | 120.4 |
| load cells +x | 119.0 | 99.2 |
| load cells -x | 103.9 | 43.1 |
| load cells +y | 103.6 | 49.8 |
| load cells -y | 132.6 | 80.8 |
| camera pole | 117.5 | 102.0 |
| camera | 263.2 | 281.3 |
| depth limit | 99.6 | 39.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 4.12 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 6.04 s, left: DEGRADED -> NOMINAL (clear)
  - t = 17.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 19.0 s, left: DEGRADED -> NOMINAL (clear)
  - t = 29.18 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 30.98 s, left: DEGRADED -> NOMINAL (clear)
  - t = 42.28 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 44.04 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 6162; late control ticks: 0.
- Controller replies read: {'right': 3101, 'left': 3060}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
