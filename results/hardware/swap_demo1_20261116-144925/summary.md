# Simulation: task swap (2026-11-16 14:49)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 10.2 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.7 mm (to the task goal: right 1.1 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.2 mm, left 5.1 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.8 | 46 |
| shaft - shaft (surface) | 31.8 | 20 |
| shaft - camera pole | 99.3 | 20 |
| shaft - camera | 112.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.9 | 116.6 |
| frame back | 108.5 | 56.9 |
| frame right | 108.8 | 71.1 |
| frame left | 133.9 | 120.7 |
| load cells +x | 103.3 | 76.5 |
| load cells -x | 96.2 | 35.0 |
| load cells +y | 93.6 | 33.8 |
| load cells -y | 134.1 | 78.1 |
| camera pole | 116.9 | 102.8 |
| camera | 263.7 | 281.5 |
| depth limit | 89.6 | 29.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 2:
  - t = 3.22 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 7.42 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 1464; late control ticks: 0.
- Controller replies read: {'right': 731, 'left': 733}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
