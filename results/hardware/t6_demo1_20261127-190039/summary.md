# Simulation: task t6 (2026-11-27 19:04)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 104.72 s** (both tips settled within 4.3 mm of the plan's end); plan 105.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.7 mm, left 1.2 mm (to the task goal: right 0.7 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.0 mm, left 4.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 105.0 s, both arms moving 10.6 s; right of way held: knife (right) 0.8 s, gripper (left) 0.0 s.

- plan t 1.3 s: right of way to the **knife (right)** (closest to its target; to target: knife 15.3 mm, gripper 56.1 mm)
- plan t 1.3 s: gripper (left) makes way toward [408, 135, 115]
- plan t 2.1 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.3 | 46 |
| shaft - shaft (surface) | 45.3 | 20 |
| shaft - camera pole | 248.3 | 20 |
| shaft - camera | 146.8 | 20 |
| shaft - obstacle (pencil) | 35.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 309.7 | 283.5 |
| camera | 350.9 | 337.4 |
| plate | 45.6 | 92.9 |
| depth limit | 15.8 | 14.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 5.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 88.24 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.5 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 96.68 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.6 % of the nominal commands.
- ServoJ commands streamed: 13136; late control ticks: 0.
- Controller replies read: {'right': 6634, 'left': 6502}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
