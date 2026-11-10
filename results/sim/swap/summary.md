# Simulation: task swap (2026-11-10 20:48)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 29.36 s** (both tips settled within 4.3 mm of the plan's end); plan 12.5 s, run x2.4 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.2 mm, left 2.8 mm (to the task goal: right 8.9 / left 10.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.8 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.0 | 46 |
| shaft - shaft (surface) | 30.5 | 20 |
| shaft - camera pole | 138.2 | 20 |
| shaft - camera | 54.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 180.6 | 136.0 |
| frame back | 120.8 | 122.6 |
| frame right | 128.2 | 122.4 |
| frame left | 131.2 | 128.2 |
| load cells +x | 98.9 | 91.4 |
| load cells -x | 94.9 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 128.8 | 92.0 |
| camera pole | 137.6 | 145.6 |
| camera | 128.1 | 130.9 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3154; late control ticks: 0.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
