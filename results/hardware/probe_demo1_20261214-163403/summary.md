# Simulation: task probe (2026-12-14 16:35)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 33.66 s** (both tips settled within 4.3 mm of the plan's end); plan 33.5 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.0 mm, left 1.3 mm (to the task goal: right 3.2 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.5 mm, left 4.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 33.5 s, both arms moving 10.8 s; right of way held: knife (right) 2.0 s, gripper (left) 0.0 s.

- plan t 6.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 6.1 s: gripper (left) makes way toward [417, 174, 176]
- plan t 6.6 s: knife (right) at its goal, roles released
- plan t 13.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 13.1 s: gripper (left) makes way toward [417, 189, 176]
- plan t 13.6 s: knife (right) at its goal, roles released
- plan t 20.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 20.1 s: gripper (left) makes way toward [406, 174, 190]
- plan t 20.6 s: knife (right) at its goal, roles released
- plan t 27.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 27.1 s: gripper (left) makes way toward [406, 159, 190]
- plan t 27.6 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 75.3 | 20 |
| tip - tip (centres) | 83.3 | 28 |
| shaft - shaft (surface) | 75.3 | 7 |
| shaft - camera pole | 116.6 | 7 |
| shaft - camera | 18.3 | 7 |
| instrument housing, nearest (right housing-camera) | 28.5 | 7 |
| shaft - obstacle (pencil) | 17.5 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 162.8 | 129.5 |
| camera | 203.2 | 198.1 |
| plate | 21.5 | 94.2 |
| depth limit | 11.5 | 84.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 3.7 % of the nominal commands.
- ServoJ commands streamed: 5057; late control ticks: 0.
- Controller replies read: {'right': 2758, 'left': 2299}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
