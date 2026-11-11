# Simulation: task swap (2026-11-11 11:41)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (pfaces).
- **Task time: 44.52 s** (both tips settled within 4.3 mm of the plan's end); plan 13.5 s, run x3.39 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 0.8 mm (to the task goal: right 1.2 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.4 mm, left 2.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 70.7 | 46 |
| shaft - shaft (surface) | 35.2 | 20 |
| shaft - camera pole | 137.2 | 20 |
| shaft - camera | 39.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 180.6 | 136.1 |
| frame back | 120.5 | 122.6 |
| frame right | 128.2 | 122.6 |
| frame left | 128.5 | 128.2 |
| load cells +x | 98.6 | 91.3 |
| load cells -x | 94.9 | 90.0 |
| load cells +y | 90.0 | 90.0 |
| load cells -y | 128.8 | 92.0 |
| camera pole | 139.3 | 172.8 |
| camera | 128.3 | 142.6 |
| depth limit | 85.0 | 85.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4736; late control ticks: 0.
- Controller replies read: {'right': 2368, 'left': 2368}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
