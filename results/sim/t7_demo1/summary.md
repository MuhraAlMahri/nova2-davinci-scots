# Simulation: task t7 (2026-11-19 21:17)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 58.48 s** (both tips settled within 4.3 mm of the plan's end); plan 59.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 1.2 mm (to the task goal: right 0.9 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.5 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 58.9 | 46 |
| shaft - shaft (surface) | 32.0 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 103.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 101.9 | 59.0 |
| frame back | 52.8 | 57.2 |
| frame right | 105.7 | 70.5 |
| frame left | 63.3 | 120.6 |
| load cells +x | 21.4 | 73.5 |
| load cells -x | 53.1 | 23.5 |
| load cells +y | 18.4 | 43.7 |
| load cells -y | 65.0 | 25.9 |
| camera pole | 117.1 | 102.1 |
| camera | 262.7 | 281.3 |
| depth limit | 12.9 | 15.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 21.78 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 37.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 4.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 6.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 17.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 41.94 s, left: DEGRADED -> NOMINAL (clear)
  - t = 52.54 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 54.82 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 13.2 % of the nominal commands.
- ServoJ commands streamed: 6282; late control ticks: 0.
- Controller replies read: {'right': 3141, 'left': 3141}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
