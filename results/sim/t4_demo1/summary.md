# Simulation: task t4 (2026-11-25 13:41)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- **T4 sponge move [8.0, 0.0] mm:** hold at 8.54 s (plan clock 8.54 s), resume at 12.54 s (plan clock 8.78 s); held 4.0 s
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 25.5 s** (both tips settled within 4.3 mm of the plan's end); plan 21.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 2.4 mm (to the task goal: right 0.9 / left 2.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 6.6 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 21.3 s, both arms moving 16.1 s; right of way held: knife (right) 9.7 s, gripper (left) 6.5 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [410, 355, 83]
- plan t 3.5 s: gripper (left) makes way toward [410, 355, 43]
- plan t 4.6 s: knife (right) at its goal, roles released
- plan t 5.6 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 158.9 mm)
- plan t 5.6 s: knife (right) makes way toward [327, 353, 140]
- plan t 7.0 s: knife (right) makes way toward [248, 352, 140]
- plan t 11.0 s: knife (right) makes way toward [248, 352, 100]
- plan t 11.9 s: gripper (left) at its goal, roles released
- plan t 12.0 s: right of way to the **gripper (left)** (closest to its target; to target: knife 111.6 mm, gripper 1.0 mm)
- plan t 12.0 s: knife (right) makes way toward [248, 351, 162]
- plan t 12.2 s: gripper (left) at its goal, roles released
- plan t 12.5 s: right of way to the **knife (right)** (closest to its target; to target: knife 105.1 mm, gripper 0.0 mm)
- plan t 12.5 s: gripper (left) makes way toward [271, 231, 147]
- plan t 14.5 s: gripper (left) makes way toward [311, 231, 147]
- plan t 16.5 s: gripper (left) makes way toward [350, 231, 147]
- plan t 17.6 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 69.3 | 46 |
| shaft - shaft (surface) | 42.5 | 20 |
| shaft - camera pole | 86.5 | 20 |
| shaft - camera | 104.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 88.5 | 93.2 |
| camera | 279.4 | 281.8 |
| depth limit | 112.2 | 49.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2914; late control ticks: 0.
- Controller replies read: {'right': 1457, 'left': 1457}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
