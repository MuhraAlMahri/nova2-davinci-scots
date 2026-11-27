# Simulation: task t9 (2026-11-27 15:54)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right synthesized (pfaces); left synthesized (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap forward, swap back, t9_work forward; certified by plan.check)).
- **Task time: 102.06 s** (both tips settled within 4.3 mm of the plan's end); plan 102.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 1.2 mm (to the task goal: right 1.0 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.2 mm, left 5.0 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 102.4 s, both arms moving 39.0 s; right of way held: knife (right) 13.9 s, gripper (left) 14.1 s.

- plan t 0.0 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (forward)) s: gripper (left) makes way toward [436, 159, 83]
- plan t 2.9 (swap (forward)) s: gripper (left) makes way toward [436, 99, 83]
- plan t 4.6 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 4.6 (swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 163.2 mm)
- plan t 4.6 (swap (forward)) s: knife (right) makes way toward [361, 175, 158]
- plan t 6.2 (swap (forward)) s: knife (right) makes way toward [321, 175, 158]
- plan t 8.2 (swap (forward)) s: knife (right) makes way toward [282, 175, 158]
- plan t 10.2 (swap (forward)) s: knife (right) makes way toward [282, 175, 118]
- plan t 12.1 (swap (forward)) s: gripper (left) at its goal, roles released
- plan t 12.3 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 100.1 mm, gripper 0.0 mm)
- plan t 12.3 (swap (forward)) s: gripper (left) makes way toward [289, 89, 80]
- plan t 15.3 (swap (forward)) s: gripper (left) makes way toward [289, 49, 81]
- plan t 17.0 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 0.0 (swap (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (back)) s: gripper (left) makes way toward [289, 89, 80]
- plan t 3.0 (swap (back)) s: gripper (left) makes way toward [274, 65, 52]
- plan t 4.4 (swap (back)) s: gripper (left) makes way toward [302, 65, 81]
- plan t 4.6 (swap (back)) s: knife (right) at its goal, roles released
- plan t 6.2 (swap (back)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 119.6 mm)
- plan t 6.2 (swap (back)) s: knife (right) makes way toward [284, 169, 159]
- plan t 8.0 (swap (back)) s: knife (right) makes way toward [284, 89, 159]
- plan t 10.6 (swap (back)) s: gripper (left) at its goal, roles released
- plan t 3.2 (t9_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 62.0 mm, gripper 44.2 mm)
- plan t 3.2 (t9_work (forward)) s: knife (right) makes way toward [282, 151, 81]
- plan t 4.9 (t9_work (forward)) s: knife (right) makes way toward [283, 151, 121]
- plan t 5.4 (t9_work (forward)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.2 | 46 |
| shaft - shaft (surface) | 29.6 | 20 |
| shaft - camera pole | 176.0 | 20 |
| shaft - camera | 67.2 | 20 |
| shaft - obstacle (pencil) | 24.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 266.4 | 283.5 |
| camera | 312.0 | 336.7 |
| pencil | 44.2 | 28.9 |
| plate | 42.6 | 41.1 |
| slider | 63.3 | 69.1 |
| depth limit | 17.2 | 15.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 39.14 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 84.16 s, right: DEGRADED -> NOMINAL (clear)
  - t = 24.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 24.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 39.76 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 92.5 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 21.7 % of the nominal commands.
- ServoJ commands streamed: 10544; late control ticks: 0.
- Controller replies read: {'right': 5272, 'left': 5272}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
