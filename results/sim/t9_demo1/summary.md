# Simulation: task t9 (2026-11-25 14:12)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap forward, swap back, t9_work forward; certified by plan.check)).
- **Task time: 105.92 s** (both tips settled within 4.3 mm of the plan's end); plan 105.7 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 2.7 mm (to the task goal: right 1.4 / left 2.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.8 mm, left 5.0 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 105.7 s, both arms moving 39.6 s; right of way held: knife (right) 14.3 s, gripper (left) 13.7 s.

- plan t 0.0 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (forward)) s: gripper (left) makes way toward [410, 355, 83]
- plan t 3.5 (swap (forward)) s: gripper (left) makes way toward [410, 355, 43]
- plan t 4.6 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 5.6 (swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 158.9 mm)
- plan t 5.6 (swap (forward)) s: knife (right) makes way toward [327, 353, 140]
- plan t 7.0 (swap (forward)) s: knife (right) makes way toward [248, 352, 140]
- plan t 11.0 (swap (forward)) s: knife (right) makes way toward [248, 352, 100]
- plan t 11.9 (swap (forward)) s: gripper (left) at its goal, roles released
- plan t 12.0 (swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 111.6 mm, gripper 1.0 mm)
- plan t 12.0 (swap (forward)) s: knife (right) makes way toward [248, 351, 162]
- plan t 12.2 (swap (forward)) s: gripper (left) at its goal, roles released
- plan t 12.5 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 105.1 mm, gripper 0.0 mm)
- plan t 12.5 (swap (forward)) s: gripper (left) makes way toward [271, 231, 147]
- plan t 14.5 (swap (forward)) s: gripper (left) makes way toward [311, 231, 147]
- plan t 16.5 (swap (forward)) s: gripper (left) makes way toward [350, 231, 147]
- plan t 17.6 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 0.0 (swap (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (back)) s: gripper (left) makes way toward [265, 230, 140]
- plan t 2.0 (swap (back)) s: gripper (left) makes way toward [265, 231, 100]
- plan t 4.0 (swap (back)) s: gripper (left) makes way toward [260, 195, 84]
- plan t 4.6 (swap (back)) s: knife (right) at its goal, roles released
- plan t 6.3 (swap (back)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 116.4 mm)
- plan t 6.3 (swap (back)) s: knife (right) makes way toward [251, 348, 158]
- plan t 8.0 (swap (back)) s: knife (right) makes way toward [251, 348, 118]
- plan t 10.9 (swap (back)) s: gripper (left) at its goal, roles released
- plan t 2.8 (t9_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 66.0 mm, gripper 52.2 mm)
- plan t 2.8 (t9_work (forward)) s: knife (right) makes way toward [256, 329, 87]
- plan t 4.6 (t9_work (forward)) s: knife (right) makes way toward [257, 329, 127]
- plan t 5.4 (t9_work (forward)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 52.7 | 46 |
| shaft - shaft (surface) | 43.2 | 20 |
| shaft - camera pole | 86.5 | 20 |
| shaft - camera | 111.8 | 20 |
| shaft - obstacle (pencil) | 24.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 88.5 | 93.2 |
| camera | 264.0 | 279.8 |
| pencil | 43.4 | 28.0 |
| depth limit | 16.2 | 15.4 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 10:
  - t = 36.62 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-pencil))
  - t = 37.14 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 37.16 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 43.84 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 88.06 s, right: DEGRADED -> NOMINAL (clear)
  - t = 36.62 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-pencil))
  - t = 37.14 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 37.16 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 43.56 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 96.44 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: shafts: first at t = 36.62 s, 1 ticks
  - left: shafts: first at t = 36.62 s, 1 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 10866; late control ticks: 0.
- Controller replies read: {'right': 5433, 'left': 5433}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
