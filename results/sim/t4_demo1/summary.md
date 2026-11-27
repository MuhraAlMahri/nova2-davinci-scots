# Simulation: task t4 (2026-11-27 15:39)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- **T4 sponge move [8.0, 0.0] mm:** hold at 7.74 s (plan clock 7.74 s), resume at 11.74 s (plan clock 7.98 s); held 4.0 s
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 23.46 s** (both tips settled within 4.3 mm of the plan's end); plan 19.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.9 mm, left 2.0 mm (to the task goal: right 2.0 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.3 mm, left 4.6 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 19.3 s, both arms moving 15.9 s; right of way held: knife (right) 8.4 s, gripper (left) 7.5 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [436, 159, 83]
- plan t 2.9 s: gripper (left) makes way toward [436, 99, 83]
- plan t 4.6 s: knife (right) at its goal, roles released
- plan t 4.6 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 163.2 mm)
- plan t 4.6 s: knife (right) makes way toward [361, 175, 158]
- plan t 6.2 s: knife (right) makes way toward [301, 175, 158]
- plan t 9.2 s: knife (right) makes way toward [302, 175, 118]
- plan t 11.2 s: knife (right) makes way toward [302, 175, 159]
- plan t 12.1 s: gripper (left) at its goal, roles released
- plan t 12.2 s: right of way to the **knife (right)** (closest to its target; to target: knife 82.1 mm, gripper 0.0 mm)
- plan t 12.2 s: gripper (left) makes way toward [289, 89, 100]
- plan t 14.2 s: gripper (left) makes way toward [274, 74, 67]
- plan t 16.0 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 77.6 | 46 |
| shaft - shaft (surface) | 45.8 | 20 |
| shaft - camera pole | 166.6 | 20 |
| shaft - camera | 56.6 | 20 |
| shaft - obstacle (pencil) | 37.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 266.4 | 284.7 |
| camera | 312.0 | 337.8 |
| plate | 72.3 | 41.1 |
| slider | 60.1 | 69.1 |
| depth limit | 109.3 | 62.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2714; late control ticks: 0.
- Controller replies read: {'right': 1357, 'left': 1357}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
