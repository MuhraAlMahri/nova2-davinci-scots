# Simulation: task t7 (2026-11-27 16:05)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 110.2 s** (both tips settled within 4.3 mm of the plan's end); plan 109.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.9 mm (to the task goal: right 1.2 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.9 mm, left 7.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 109.6 s, both arms moving 69.7 s; right of way held: knife (right) 38.3 s, gripper (left) 26.9 s.

- plan t 0.0 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (forward)) s: gripper (left) makes way toward [436, 159, 83]
- plan t 2.9 (swap (forward)) s: gripper (left) makes way toward [436, 99, 83]
- plan t 4.6 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 4.6 (swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 163.2 mm)
- plan t 4.6 (swap (forward)) s: knife (right) makes way toward [361, 175, 158]
- plan t 6.2 (swap (forward)) s: knife (right) makes way toward [301, 175, 158]
- plan t 9.2 (swap (forward)) s: knife (right) makes way toward [302, 175, 118]
- plan t 11.2 (swap (forward)) s: knife (right) makes way toward [302, 175, 159]
- plan t 12.1 (swap (forward)) s: gripper (left) at its goal, roles released
- plan t 12.2 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 82.1 mm, gripper 0.0 mm)
- plan t 12.2 (swap (forward)) s: gripper (left) makes way toward [289, 89, 100]
- plan t 14.2 (swap (forward)) s: gripper (left) makes way toward [274, 74, 67]
- plan t 15.9 (swap (forward)) s: gripper (left) makes way toward [314, 74, 67]
- plan t 16.0 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 13.7 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 41.0 mm, gripper 18.0 mm)
- plan t 13.7 (t7_work (forward)) s: gripper (left) makes way toward [328, 37, 55]
- plan t 16.3 (t7_work (forward)) s: gripper (left) makes way toward [296, 58, 67]
- plan t 17.8 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 17.8 (t7_work (forward)) s: gripper (left) rejoins its route at [345, 40, 80]
- plan t 30.1 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 27.2 mm)
- plan t 30.1 (t7_work (forward)) s: knife (right) makes way toward [402, 103, 27] (slides back along its cut)
- plan t 30.2 (t7_work (forward)) s: knife (right) makes way toward [402, 104, 27] (slides back along its cut)
- plan t 30.4 (t7_work (forward)) s: knife (right) makes way toward [402, 105, 27] (slides back along its cut)
- plan t 31.4 (t7_work (forward)) s: knife (right) makes way toward [402, 104, 27] (slides back along its cut)
- plan t 31.5 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 31.5 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 1.0 mm, gripper 41.2 mm)
- plan t 31.5 (t7_work (forward)) s: gripper (left) makes way toward [370, 160, 151]
- plan t 31.7 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 31.7 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 42.3 mm)
- plan t 31.7 (t7_work (forward)) s: knife (right) makes way toward [402, 103, 27] (slides back along its cut)
- plan t 33.6 (t7_work (forward)) s: knife (right) makes way toward [402, 104, 27] (slides back along its cut)
- plan t 33.9 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 33.9 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 2.2 mm, gripper 32.6 mm)
- plan t 33.9 (t7_work (forward)) s: gripper (left) makes way toward [358, 157, 104]
- plan t 34.2 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 34.8 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 23.6 mm)
- plan t 34.8 (t7_work (forward)) s: knife (right) makes way toward [402, 103, 27] (slides back along its cut)
- plan t 34.9 (t7_work (forward)) s: knife (right) makes way toward [402, 104, 27] (slides back along its cut)
- plan t 35.0 (t7_work (forward)) s: knife (right) makes way toward [402, 105, 27] (slides back along its cut)
- plan t 35.1 (t7_work (forward)) s: knife (right) makes way toward [402, 106, 27] (slides back along its cut)
- plan t 35.5 (t7_work (forward)) s: knife (right) makes way toward [402, 107, 27] (slides back along its cut)
- plan t 36.0 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 36.1 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 5.1 mm, gripper 11.2 mm)
- plan t 36.1 (t7_work (forward)) s: gripper (left) makes way toward [412, 121, 46]
- plan t 36.6 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 40.5 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 89.0 mm, gripper 21.0 mm)
- plan t 40.5 (t7_work (forward)) s: gripper (left) makes way toward [429, 110, 81]
- plan t 44.0 (t7_work (forward)) s: gripper (left) makes way toward [445, 128, 113]
- plan t 46.4 (t7_work (forward)) s: gripper (left) makes way toward [445, 128, 153]
- plan t 48.4 (t7_work (forward)) s: gripper (left) makes way toward [445, 128, 112]
- plan t 49.5 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 50.0 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 110.7 mm, gripper 110.4 mm)
- plan t 50.0 (t7_work (forward)) s: knife (right) makes way toward [401, 54, 32]
- plan t 58.6 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 58.6 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 141.9 mm, gripper 88.3 mm)
- plan t 58.6 (t7_work (forward)) s: knife (right) makes way toward [318, 54, 32]
- plan t 62.5 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 62.5 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 154.0 mm, gripper 45.6 mm)
- plan t 62.5 (t7_work (forward)) s: knife (right) makes way toward [277, 32, 43]
- plan t 64.6 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 64.6 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 170.9 mm, gripper 0.0 mm)
- plan t 64.6 (t7_work (forward)) s: gripper (left) makes way toward [349, 89, 140]
- plan t 67.9 (t7_work (forward)) s: gripper (left) makes way toward [349, 49, 140]
- plan t 69.9 (t7_work (forward)) s: gripper (left) makes way toward [389, 50, 140]
- plan t 71.9 (t7_work (forward)) s: gripper (left) makes way toward [428, 50, 140]
- plan t 75.8 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 0.0 (swap (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (back)) s: gripper (left) makes way toward [346, 89, 83]
- plan t 3.0 (swap (back)) s: gripper (left) makes way toward [359, 66, 52]
- plan t 4.6 (swap (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 60.4 | 46 |
| shaft - shaft (surface) | 25.9 | 20 |
| shaft - camera pole | 165.1 | 20 |
| shaft - camera | 54.3 | 20 |
| shaft - obstacle (pencil) | 27.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 266.4 | 284.7 |
| camera | 312.0 | 333.1 |
| plate | 43.3 | 41.1 |
| slider | 59.7 | 69.1 |
| depth limit | 12.8 | 15.4 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 15:
  - t = 25.58 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.66 s, right: DEGRADED -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 55.18 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 55.2 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 55.2 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 86.78 s, right: DEGRADED -> NOMINAL (clear)
  - t = 26.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 36.42 s, left: DEGRADED -> NOMINAL (clear)
  - t = 54.66 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 55.18 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 55.2 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 55.62 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 63.16 s, left: DEGRADED -> NOMINAL (clear)
  - t = 78.0 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 80.02 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: shafts: first at t = 54.66 s, 1 ticks
  - left: shafts: first at t = 54.66 s, 1 ticks
- SCOTS filter changed 5.4 % of the nominal commands.
- ServoJ commands streamed: 11256; late control ticks: 0.
- Controller replies read: {'right': 5628, 'left': 5628}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
