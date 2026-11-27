# Simulation: task t4 (2026-11-27 19:30)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- **T4 sponge move [8.0, 0.0] mm:** hold at 7.74 s (plan clock 7.74 s), resume at 11.74 s (plan clock 7.98 s); held 4.0 s
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 23.5 s** (both tips settled within 4.3 mm of the plan's end); plan 19.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.2 mm, left 1.3 mm (to the task goal: right 2.3 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.4 mm, left 5.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 19.3 s, both arms moving 16.9 s; right of way held: knife (right) 9.5 s, gripper (left) 7.4 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [434, 174, 83]
- plan t 2.9 s: gripper (left) makes way toward [435, 114, 83]
- plan t 4.6 s: knife (right) at its goal, roles released
- plan t 4.6 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 165.5 mm)
- plan t 4.6 s: knife (right) makes way toward [360, 173, 160]
- plan t 6.1 s: knife (right) makes way toward [280, 173, 160]
- plan t 10.1 s: knife (right) makes way toward [281, 173, 120]
- plan t 12.0 s: gripper (left) at its goal, roles released
- plan t 12.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 102.6 mm, gripper 0.0 mm)
- plan t 12.1 s: gripper (left) makes way toward [289, 89, 80]
- plan t 15.1 s: gripper (left) makes way toward [289, 49, 81]
- plan t 17.0 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 70.9 | 46 |
| shaft - shaft (surface) | 37.6 | 20 |
| shaft - camera pole | 168.7 | 20 |
| shaft - camera | 58.6 | 20 |
| shaft - obstacle (pencil) | 49.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 268.4 | 275.5 |
| camera | 311.5 | 337.8 |
| plate | 93.5 | 53.0 |
| depth limit | 113.3 | 69.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2714; late control ticks: 0.
- Controller replies read: {'right': 1357, 'left': 1357}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
