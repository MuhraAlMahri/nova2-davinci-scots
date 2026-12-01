# Simulation: task probe (2026-12-01 11:00)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 35.66 s** (both tips settled within 4.3 mm of the plan's end); plan 35.9 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 2.6 mm (to the task goal: right 1.5 / left 2.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.1 mm, left 5.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 35.9 s, both arms moving 7.6 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 79.8 | 20 |
| tip - tip (centres) | 87.8 | 28 |
| shaft - shaft (surface) | 79.8 | 20 |
| shaft - camera pole | 225.5 | 20 |
| shaft - camera | 114.6 | 20 |
| shaft - obstacle (pencil) | 51.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 307.7 | 281.5 |
| camera | 348.1 | 335.3 |
| plate | 71.3 | 93.6 |
| plate sponge | 116.4 | 94.7 |
| depth limit | 12.3 | 129.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 1.5 % of the nominal commands.
- ServoJ commands streamed: 6542; late control ticks: 0.
- Controller replies read: {'right': 3196, 'left': 3346}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
