# Simulation: task t9 (2026-11-27 19:09)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, swap back, t9_work forward; certified by plan.check)).
- **Task time: 102.78 s** (both tips settled within 4.3 mm of the plan's end); plan 102.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 2.5 mm (to the task goal: right 1.0 / left 2.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.3 mm, left 6.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 102.5 s, both arms moving 39.9 s; right of way held: knife (right) 14.1 s, gripper (left) 14.4 s.

- plan t 0.0 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (forward)) s: gripper (left) makes way toward [434, 174, 83]
- plan t 2.9 (swap (forward)) s: gripper (left) makes way toward [435, 114, 83]
- plan t 4.6 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 4.6 (swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 165.5 mm)
- plan t 4.6 (swap (forward)) s: knife (right) makes way toward [360, 173, 160]
- plan t 6.1 (swap (forward)) s: knife (right) makes way toward [280, 173, 160]
- plan t 10.1 (swap (forward)) s: knife (right) makes way toward [281, 173, 120]
- plan t 12.0 (swap (forward)) s: gripper (left) at its goal, roles released
- plan t 12.1 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 102.6 mm, gripper 0.0 mm)
- plan t 12.1 (swap (forward)) s: gripper (left) makes way toward [289, 89, 80]
- plan t 15.1 (swap (forward)) s: gripper (left) makes way toward [289, 49, 81]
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
- plan t 2.8 (t9_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 66.0 mm, gripper 52.2 mm)
- plan t 2.8 (t9_work (forward)) s: knife (right) makes way toward [280, 148, 87]
- plan t 4.6 (t9_work (forward)) s: knife (right) makes way toward [281, 148, 127]
- plan t 5.4 (t9_work (forward)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.1 | 46 |
| shaft - shaft (surface) | 29.5 | 20 |
| shaft - camera pole | 187.8 | 20 |
| shaft - camera | 77.0 | 20 |
| shaft - obstacle (pencil) | 24.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 267.2 | 275.4 |
| camera | 310.2 | 335.0 |
| pencil | 42.9 | 27.9 |
| plate | 46.1 | 52.8 |
| depth limit | 16.6 | 14.1 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 12:
  - t = 33.46 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-pencil))
  - t = 33.98 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 34.0 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 40.78 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 84.86 s, right: DEGRADED -> NOMINAL (clear)
  - t = 24.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 24.56 s, left: DEGRADED -> NOMINAL (clear)
  - t = 33.46 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-pencil))
  - t = 33.98 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 34.0 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 40.26 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 93.32 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: shafts: first at t = 33.46 s, 1 ticks
  - left: shafts: first at t = 33.46 s, 1 ticks
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 11712; late control ticks: 0.
- Controller replies read: {'right': 5888, 'left': 5822}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
