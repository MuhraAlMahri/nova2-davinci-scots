# Simulation: task swap (2026-11-11 11:50)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); first run +10 mm at 5 mm/s; plan: cache + 10 mm, re-checked (pfaces).
- **Task time: 89.8 s** (both tips settled within 4.3 mm of the plan's end); plan 13.5 s, run x6.79 slower under the 5 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.5 mm, left 2.3 mm (to the task goal: right 2.5 / left 2.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.5 mm, left 2.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 68.8 | 46 |
| shaft - shaft (surface) | 35.7 | 20 |
| shaft - camera pole | 138.3 | 20 |
| shaft - camera | 39.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 187.4 | 145.9 |
| frame back | 130.5 | 132.4 |
| frame right | 137.6 | 132.7 |
| frame left | 138.2 | 137.6 |
| load cells +x | 107.3 | 100.9 |
| load cells -x | 104.4 | 100.0 |
| load cells +y | 100.0 | 100.0 |
| load cells -y | 136.0 | 102.2 |
| camera pole | 140.2 | 173.4 |
| camera | 119.0 | 133.9 |
| depth limit | 95.0 | 95.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 9318; late control ticks: 0.
- Controller replies read: {'right': 4659, 'left': 4659}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
