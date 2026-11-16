# Simulation: task swap (2026-11-16 17:14)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 36 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 47.74 s** (both tips settled within 4.3 mm of the plan's end); plan 49.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.6 mm, left 1.4 mm (to the task goal: right 91.1 / left 115.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.7 mm, left 5.4 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.8 | 46 |
| shaft - shaft (surface) | 31.3 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 103.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.1 | 116.5 |
| frame back | 108.5 | 56.6 |
| frame right | 108.6 | 70.7 |
| frame left | 134.0 | 120.2 |
| load cells +x | 119.0 | 99.1 |
| load cells -x | 103.9 | 42.9 |
| load cells +y | 103.5 | 50.0 |
| load cells -y | 132.4 | 80.9 |
| camera pole | 117.0 | 102.3 |
| camera | 262.5 | 281.3 |
| depth limit | 99.5 | 38.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 4.12 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 5.98 s, left: DEGRADED -> NOMINAL (clear)
  - t = 17.26 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 19.0 s, left: DEGRADED -> NOMINAL (clear)
  - t = 29.14 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 30.96 s, left: DEGRADED -> NOMINAL (clear)
  - t = 42.22 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 44.0 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5202; late control ticks: 0.
- Controller replies read: {'right': 2601, 'left': 2601}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
