# Simulation: task swap (2026-11-13 17:50)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (cross (geometric; certified by plan.check)).
- **Task time: 38.26 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.9 mm, left 1.7 mm (to the task goal: right 1.9 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.3 mm, left 2.3 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 22.0 mm, gripper 52.4 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.5 | 46 |
| shaft - shaft (surface) | 31.0 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 114.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 117.0 |
| frame back | 110.5 | 57.9 |
| frame right | 109.0 | 70.7 |
| frame left | 136.2 | 120.3 |
| load cells +x | 104.8 | 76.0 |
| load cells -x | 96.4 | 35.5 |
| load cells +y | 95.4 | 35.0 |
| load cells -y | 134.1 | 78.0 |
| camera pole | 118.8 | 103.0 |
| camera | 264.9 | 281.7 |
| depth limit | 90.0 | 31.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 2:
  - t = 13.18 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 27.68 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4292; late control ticks: 0.
- Controller replies read: {'right': 2146, 'left': 2146}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
