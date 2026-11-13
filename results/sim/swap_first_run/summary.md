# Simulation: task swap (2026-11-13 17:58)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); first run +0 mm at 5 mm/s; plan: cache + 0 mm, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 78.54 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x7.2 slower under the 5 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.1 mm, left 2.9 mm (to the task goal: right 3.1 / left 2.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.3 mm, left 3.3 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.6 | 46 |
| shaft - shaft (surface) | 30.0 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 115.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 117.5 |
| frame back | 110.9 | 58.6 |
| frame right | 109.0 | 71.0 |
| frame left | 136.8 | 120.6 |
| load cells +x | 105.0 | 76.2 |
| load cells -x | 96.4 | 36.4 |
| load cells +y | 95.9 | 35.9 |
| load cells -y | 133.6 | 77.9 |
| camera pole | 120.0 | 103.0 |
| camera | 265.9 | 281.7 |
| depth limit | 90.0 | 31.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 10:
  - t = 26.64 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.66 s, left: DEGRADED -> NOMINAL (clear)
  - t = 55.68 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.72 s, left: DEGRADED -> NOMINAL (clear)
  - t = 55.74 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.78 s, left: DEGRADED -> NOMINAL (clear)
  - t = 55.8 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.84 s, left: DEGRADED -> NOMINAL (clear)
  - t = 55.86 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.68 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 8434; late control ticks: 0.
- Controller replies read: {'right': 4217, 'left': 4217}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
