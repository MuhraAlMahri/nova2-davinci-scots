# Simulation: task t7 (2026-11-25 14:07)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 118.84 s** (both tips settled within 4.3 mm of the plan's end); plan 118.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 1.2 mm (to the task goal: right 1.3 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.7 mm, left 7.4 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 118.6 s, both arms moving 73.5 s; right of way held: knife (right) 41.0 s, gripper (left) 27.1 s.

- plan t 0.0 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (forward)) s: gripper (left) makes way toward [410, 355, 83]
- plan t 3.5 (swap (forward)) s: gripper (left) makes way toward [410, 355, 43]
- plan t 4.6 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 5.7 (swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 156.1 mm)
- plan t 5.7 (swap (forward)) s: knife (right) makes way toward [327, 353, 140]
- plan t 7.2 (swap (forward)) s: knife (right) makes way toward [247, 353, 140]
- plan t 11.2 (swap (forward)) s: knife (right) makes way toward [247, 353, 100]
- plan t 11.9 (swap (forward)) s: gripper (left) at its goal, roles released
- plan t 12.0 (swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 112.2 mm, gripper 1.0 mm)
- plan t 12.0 (swap (forward)) s: knife (right) makes way toward [247, 352, 86]
- plan t 12.2 (swap (forward)) s: gripper (left) at its goal, roles released
- plan t 12.7 (swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 101.9 mm, gripper 0.0 mm)
- plan t 12.7 (swap (forward)) s: gripper (left) makes way toward [270, 231, 149]
- plan t 14.7 (swap (forward)) s: gripper (left) makes way toward [310, 231, 149]
- plan t 16.7 (swap (forward)) s: gripper (left) makes way toward [349, 231, 149]
- plan t 17.7 (swap (forward)) s: knife (right) at its goal, roles released
- plan t 14.4 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 44.0 mm, gripper 21.0 mm)
- plan t 14.4 (t7_work (forward)) s: gripper (left) makes way toward [382, 237, 81]
- plan t 21.7 (t7_work (forward)) s: stall: new way out
- plan t 21.8 (t7_work (forward)) s: gripper (left) makes way toward [389, 232, 120]
- plan t 21.9 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 22.0 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 70.5 mm)
- plan t 22.0 (t7_work (forward)) s: knife (right) makes way toward [378, 284, 27] (slides back along its cut)
- plan t 22.1 (t7_work (forward)) s: knife (right) makes way toward [378, 285, 27] (slides back along its cut)
- plan t 22.2 (t7_work (forward)) s: knife (right) makes way toward [378, 286, 27] (slides back along its cut)
- plan t 22.3 (t7_work (forward)) s: knife (right) makes way toward [378, 287, 27] (slides back along its cut)
- plan t 22.4 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 26.4 (t7_work (forward)) s: knife (right) makes way toward [338, 288, 27]
- plan t 26.5 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 26.7 (t7_work (forward)) s: knife (right) makes way toward [338, 288, 27]
- plan t 26.9 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 27.1 (t7_work (forward)) s: knife (right) makes way toward [338, 288, 27]
- plan t 27.3 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 27.5 (t7_work (forward)) s: knife (right) makes way toward [338, 288, 27]
- plan t 27.7 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 27.9 (t7_work (forward)) s: knife (right) makes way toward [338, 288, 27]
- plan t 28.1 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 28.3 (t7_work (forward)) s: knife (right) makes way toward [338, 288, 27]
- plan t 28.5 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 28.7 (t7_work (forward)) s: knife (right) makes way toward [338, 288, 27]
- plan t 28.9 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 29.0 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 29.9 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 35.0 mm, gripper 12.2 mm)
- plan t 29.9 (t7_work (forward)) s: gripper (left) makes way toward [277, 194, 40]
- plan t 31.4 (t7_work (forward)) s: gripper (left) makes way toward [317, 194, 40]
- plan t 33.4 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 33.9 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 9.9 mm)
- plan t 33.9 (t7_work (forward)) s: knife (right) makes way toward [378, 284, 27] (slides back along its cut)
- plan t 34.0 (t7_work (forward)) s: knife (right) makes way toward [378, 285, 27] (slides back along its cut)
- plan t 34.1 (t7_work (forward)) s: knife (right) makes way toward [378, 286, 27] (slides back along its cut)
- plan t 34.2 (t7_work (forward)) s: knife (right) makes way toward [378, 287, 27] (slides back along its cut)
- plan t 34.3 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 34.6 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 34.6 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 7.1 mm, gripper 18.7 mm)
- plan t 34.6 (t7_work (forward)) s: gripper (left) makes way toward [265, 191, 38]
- plan t 35.4 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 37.1 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 30.1 mm)
- plan t 37.1 (t7_work (forward)) s: knife (right) makes way toward [378, 284, 27] (slides back along its cut)
- plan t 37.2 (t7_work (forward)) s: knife (right) makes way toward [378, 285, 27] (slides back along its cut)
- plan t 37.3 (t7_work (forward)) s: knife (right) makes way toward [378, 286, 27] (slides back along its cut)
- plan t 37.4 (t7_work (forward)) s: knife (right) makes way toward [378, 287, 27] (slides back along its cut)
- plan t 37.5 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 38.6 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 38.6 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 15.0 mm, gripper 45.8 mm)
- plan t 38.6 (t7_work (forward)) s: gripper (left) makes way toward [342, 200, 38]
- plan t 40.2 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 40.3 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 68.7 mm)
- plan t 40.3 (t7_work (forward)) s: knife (right) makes way toward [378, 284, 27] (slides back along its cut)
- plan t 40.4 (t7_work (forward)) s: knife (right) makes way toward [378, 285, 27] (slides back along its cut)
- plan t 40.6 (t7_work (forward)) s: knife (right) makes way toward [378, 286, 27] (slides back along its cut)
- plan t 40.7 (t7_work (forward)) s: knife (right) makes way toward [378, 287, 27] (slides back along its cut)
- plan t 40.8 (t7_work (forward)) s: knife (right) makes way toward [378, 288, 27] (slides back along its cut)
- plan t 43.9 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 43.9 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 35.0 mm, gripper 49.0 mm)
- plan t 43.9 (t7_work (forward)) s: gripper (left) makes way toward [380, 210, 120]
- plan t 46.9 (t7_work (forward)) s: gripper (left) makes way toward [379, 194, 157]
- plan t 47.5 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 63.2 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 98.0 mm, gripper 19.0 mm)
- plan t 63.2 (t7_work (forward)) s: gripper (left) makes way toward [377, 282, 83]
- plan t 66.6 (t7_work (forward)) s: gripper (left) makes way toward [376, 296, 120]
- plan t 68.4 (t7_work (forward)) s: gripper (left) makes way toward [375, 303, 158]
- plan t 72.4 (t7_work (forward)) s: gripper (left) makes way toward [415, 303, 158]
- plan t 73.0 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 73.0 (t7_work (forward)) s: gripper (left) rejoins its route at [340, 260, 160]
- plan t 76.1 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 83.5 mm, gripper 66.1 mm)
- plan t 76.1 (t7_work (forward)) s: knife (right) makes way toward [371, 325, 98]
- plan t 78.1 (t7_work (forward)) s: knife (right) makes way toward [401, 346, 82]
- plan t 79.4 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 0.0 (swap (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap (back)) s: gripper (left) makes way toward [265, 230, 140]
- plan t 2.0 (swap (back)) s: gripper (left) makes way toward [265, 231, 100]
- plan t 4.0 (swap (back)) s: gripper (left) makes way toward [260, 195, 84]
- plan t 4.6 (swap (back)) s: knife (right) at its goal, roles released
- plan t 6.3 (swap (back)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 116.4 mm)
- plan t 6.3 (swap (back)) s: knife (right) makes way toward [251, 348, 158]
- plan t 10.9 (swap (back)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 57.4 | 46 |
| shaft - shaft (surface) | 24.9 | 20 |
| shaft - camera pole | 84.9 | 20 |
| shaft - camera | 98.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 86.9 | 93.2 |
| camera | 266.1 | 269.4 |
| depth limit | 13.2 | 15.3 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 22:
  - t = 32.1 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 55.06 s, right: DEGRADED -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 55.58 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 55.6 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 55.6 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 94.24 s, right: DEGRADED -> NOMINAL (clear)
  - t = 27.94 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.96 s, left: DEGRADED -> NOMINAL (clear)
  - t = 46.52 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 51.8 s, left: DEGRADED -> NOMINAL (clear)
  - t = 54.94 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.06 s, left: DEGRADED -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 55.58 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 55.6 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 55.8 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.68 s, left: DEGRADED -> NOMINAL (clear)
  - t = 57.6 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 57.62 s, left: DEGRADED -> NOMINAL (clear)
  - t = 62.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 62.42 s, left: DEGRADED -> NOMINAL (clear)
  - t = 79.88 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 87.0 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: shafts: first at t = 55.06 s, 1 ticks
  - left: shafts: first at t = 55.06 s, 1 ticks
- SCOTS filter changed 4.3 % of the nominal commands.
- ServoJ commands streamed: 12156; late control ticks: 0.
- Controller replies read: {'right': 6078, 'left': 6078}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
