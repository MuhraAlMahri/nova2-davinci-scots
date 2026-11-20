# Simulation: task swap (2026-11-20 01:18)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 36 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 44.66 s** (both tips settled within 4.3 mm of the plan's end); plan 46.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 0.8 mm (to the task goal: right 91.7 / left 114.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.6 mm, left 5.2 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 53.8 mm, gripper 61.8 mm.
- right: min |J3| 50.7 deg (limit 15), J5 33.3 deg from singular (limit 10), max condition number 23.8 (limit 60).
- left: min |J3| 61.2 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 20.2 (limit 60).

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.2 | 46 |
| shaft - shaft (surface) | 31.7 | 20 |
| shaft - camera pole | 98.4 | 20 |
| shaft - camera | 108.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.0 | 101.8 |
| camera | 263.0 | 281.3 |
| depth limit | 129.3 | 69.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5014; late control ticks: 0.
- Controller replies read: {'right': 2557, 'left': 2457}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
