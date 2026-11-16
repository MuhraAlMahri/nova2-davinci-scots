# Simulation: task swap (2026-11-16 11:01)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); first run +0 mm at 5 mm/s; plan: cache + 0 mm, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 78.28 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x7.2 slower under the 5 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.6 mm, left 2.8 mm (to the task goal: right 2.6 / left 2.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.2 mm, left 3.3 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.3 | 46 |
| shaft - shaft (surface) | 30.2 | 20 |
| shaft - camera pole | 99.3 | 20 |
| shaft - camera | 114.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.1 | 117.2 |
| frame back | 110.6 | 58.3 |
| frame right | 109.0 | 70.9 |
| frame left | 136.4 | 120.3 |
| load cells +x | 104.7 | 76.2 |
| load cells -x | 96.4 | 36.2 |
| load cells +y | 95.4 | 35.7 |
| load cells -y | 133.5 | 77.9 |
| camera pole | 119.5 | 102.9 |
| camera | 265.8 | 281.6 |
| depth limit | 90.0 | 31.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 26.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.78 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.0 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.64 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.72 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 33452; late control ticks: 0.
- Controller replies read: {'right': 16312, 'left': 17140}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
