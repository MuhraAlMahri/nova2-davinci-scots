# Simulation: task t4 (2026-11-19 21:31)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- **T4 sponge move [8.0, 0.0] mm:** hold at 4.62 s (plan clock 4.62 s), resume at 8.64 s (plan clock 4.86 s); held 4.02 s
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 15.86 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 1.0 mm (to the task goal: right 1.6 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 5.1 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.8 | 46 |
| shaft - shaft (surface) | 33.1 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 103.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 165.2 | 117.3 |
| frame back | 108.4 | 58.0 |
| frame right | 109.0 | 67.4 |
| frame left | 134.5 | 120.6 |
| load cells +x | 114.4 | 84.9 |
| load cells -x | 106.8 | 46.3 |
| load cells +y | 103.5 | 45.9 |
| load cells -y | 143.4 | 88.5 |
| camera pole | 116.7 | 103.0 |
| camera | 263.3 | 281.8 |
| depth limit | 99.5 | 40.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 2:
  - t = 4.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 10.48 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 1936; late control ticks: 0.
- Controller replies read: {'right': 968, 'left': 968}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
