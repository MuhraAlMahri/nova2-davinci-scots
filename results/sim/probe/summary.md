# Simulation: task probe (2026-12-01 06:23)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 127.04 s** (both tips settled within 4.3 mm of the plan's end); plan 35.9 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.6 mm, left 0.9 mm (to the task goal: right 0.8 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.8 mm, left 4.1 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 35.9 s, both arms moving 7.6 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 79.0 | 20 |
| tip - tip (centres) | 87.0 | 28 |
| shaft - shaft (surface) | 79.0 | 20 |
| shaft - camera pole | 228.7 | 20 |
| shaft - camera | 118.5 | 20 |
| shaft - obstacle (pencil) | 52.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 309.8 | 284.5 |
| camera | 351.6 | 337.2 |
| plate | 72.5 | 94.8 |
| plate sponge | 117.1 | 97.6 |
| depth limit | 12.4 | 130.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.8 % of the nominal commands.
- ServoJ commands streamed: 13228; late control ticks: 0.
- Controller replies read: {'right': 6614, 'left': 6614}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
