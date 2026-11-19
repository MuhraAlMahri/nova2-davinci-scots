# Simulation: task t6 (2026-11-18 18:25)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 49.7 s** (both tips settled within 4.3 mm of the plan's end); plan 50.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 2.6 mm (to the task goal: right 1.1 / left 2.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.4 mm, left 4.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 60.3 | 46 |
| shaft - shaft (surface) | 52.3 | 20 |
| shaft - camera pole | 97.1 | 20 |
| shaft - camera | 102.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 98.7 | 59.3 |
| frame back | 50.6 | 98.1 |
| frame right | 65.4 | 121.2 |
| frame left | 104.2 | 69.9 |
| load cells +x | 57.0 | 26.4 |
| load cells -x | 18.9 | 68.4 |
| load cells +y | 17.0 | 55.7 |
| load cells -y | 61.8 | 26.0 |
| camera pole | 142.2 | 100.6 |
| camera | 283.9 | 280.6 |
| depth limit | 11.7 | 15.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 16.92 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 32.66 s, right: DEGRADED -> NOMINAL (clear)
  - t = 12.44 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.12 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.3 % of the nominal commands.
- ServoJ commands streamed: 5322; late control ticks: 0.
- Controller replies read: {'right': 2661, 'left': 2661}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
