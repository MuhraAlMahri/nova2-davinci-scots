# Simulation: task t4 (2026-11-18 17:47)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- **T4 sponge move [8.0, 0.0] mm:** never signalled
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 10.18 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 1.5 mm (to the task goal: right 1.6 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.4 mm, left 5.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.6 | 46 |
| shaft - shaft (surface) | 32.0 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 103.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.9 | 116.2 |
| frame back | 108.1 | 56.7 |
| frame right | 109.2 | 70.4 |
| frame left | 133.1 | 120.9 |
| load cells +x | 118.3 | 100.0 |
| load cells -x | 104.4 | 43.0 |
| load cells +y | 103.2 | 50.4 |
| load cells -y | 132.5 | 80.9 |
| camera pole | 117.1 | 102.2 |
| camera | 262.8 | 281.8 |
| depth limit | 99.2 | 39.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 2:
  - t = 4.1 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 6.04 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 1464; late control ticks: 0.
- Controller replies read: {'right': 733, 'left': 731}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
