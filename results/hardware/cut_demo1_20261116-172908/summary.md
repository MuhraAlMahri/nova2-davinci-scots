# Simulation: task cut (2026-11-16 17:30)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 40.64 s** (both tips settled within 4.3 mm of the plan's end); plan 41.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.5 mm, left 1.5 mm (to the task goal: right 2.5 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.0 mm, left 3.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 65.9 | 46 |
| shaft - shaft (surface) | 57.9 | 20 |
| shaft - camera pole | 98.4 | 20 |
| shaft - camera | 103.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 73.0 | 90.0 |
| frame back | 49.3 | 70.0 |
| frame right | 90.6 | 149.2 |
| frame left | 96.6 | 40.9 |
| load cells +x | 71.8 | 24.2 |
| load cells -x | 20.6 | 81.7 |
| load cells +y | 24.3 | 44.5 |
| load cells -y | 23.6 | 41.2 |
| camera pole | 139.4 | 101.8 |
| camera | 283.1 | 279.2 |
| depth limit | 11.7 | 19.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.02 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 25.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 11.0 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 29.36 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: wrist: first at t = 21.98 s, 60 ticks
- SCOTS filter changed 4.0 % of the nominal commands.
- ServoJ commands streamed: 4408; late control ticks: 0.
- Controller replies read: {'right': 2203, 'left': 2205}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
