# Simulation: task t7 (2026-11-19 21:34)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 47.88 s** (both tips settled within 4.3 mm of the plan's end); plan 49.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 1.2 mm (to the task goal: right 0.9 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.4 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 61.1 | 46 |
| shaft - shaft (surface) | 31.9 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 103.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 102.2 | 57.9 |
| frame back | 53.0 | 57.2 |
| frame right | 106.8 | 70.4 |
| frame left | 63.3 | 120.6 |
| load cells +x | 21.4 | 73.5 |
| load cells -x | 54.2 | 23.4 |
| load cells +y | 17.9 | 43.7 |
| load cells -y | 65.3 | 25.1 |
| camera pole | 117.2 | 102.1 |
| camera | 262.7 | 281.3 |
| depth limit | 12.9 | 15.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 16.48 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 31.98 s, right: DEGRADED -> NOMINAL (clear)
  - t = 4.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 6.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 16.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 32.22 s, left: DEGRADED -> NOMINAL (clear)
  - t = 41.94 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 44.22 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 9.1 % of the nominal commands.
- ServoJ commands streamed: 5222; late control ticks: 0.
- Controller replies read: {'right': 2611, 'left': 2611}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
