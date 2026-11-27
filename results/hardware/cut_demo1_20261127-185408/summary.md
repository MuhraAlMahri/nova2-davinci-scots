# Simulation: task cut (2026-11-27 18:56)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 74.78 s** (both tips settled within 4.3 mm of the plan's end); plan 74.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.5 mm, left 1.6 mm (to the task goal: right 1.5 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.3 mm, left 16.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 74.1 s, both arms moving 13.9 s; right of way held: knife (right) 1.0 s, gripper (left) 5.4 s.

- plan t 1.7 s: right of way to the **knife (right)** (closest to its target; to target: knife 7.1 mm, gripper 46.8 mm)
- plan t 1.7 s: gripper (left) makes way toward [407, 136, 109]
- plan t 2.1 s: knife (right) at its goal, roles released
- plan t 2.8 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 40.4 mm)
- plan t 2.8 s: knife (right) makes way toward [277, 104, 98]
- plan t 4.8 s: gripper (left) at its goal, roles released
- plan t 44.1 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 3.0 mm)
- plan t 44.1 s: knife (right) makes way toward [289, 94, 140]
- plan t 44.3 s: gripper (left) at its goal, roles released
- plan t 44.4 s: right of way to the **knife (right)** (closest to its target; to target: knife 4.2 mm, gripper 59.0 mm)
- plan t 44.4 s: gripper (left) makes way toward [330, 114, 65]
- plan t 44.8 s: knife (right) at its goal, roles released
- plan t 69.7 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 1.0 mm)
- plan t 69.7 s: knife (right) makes way toward [289, 94, 140]
- plan t 69.8 s: gripper (left) at its goal, roles released
- plan t 69.8 s: right of way to the **knife (right)** (closest to its target; to target: knife 1.4 mm, gripper 87.6 mm)
- plan t 69.8 s: gripper (left) makes way toward [329, 111, 66]
- plan t 70.0 s: knife (right) at its goal, roles released
- plan t 70.2 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 84.2 mm)
- plan t 70.2 s: knife (right) makes way toward [289, 94, 140]
- plan t 73.3 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.4 | 46 |
| shaft - shaft (surface) | 43.4 | 20 |
| shaft - camera pole | 245.5 | 20 |
| shaft - camera | 135.4 | 20 |
| shaft - obstacle (pencil) | 37.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.9 | 284.7 |
| camera | 351.4 | 337.8 |
| plate | 66.4 | 41.1 |
| depth limit | 15.0 | 14.8 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 82:
  - t = 16.1 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 29.72 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.54 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.14 s, left: DEGRADED -> NOMINAL (clear)
  - t = 43.96 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 44.8 s, left: DEGRADED -> NOMINAL (clear)
  - t = 47.7 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.72 s, left: DEGRADED -> NOMINAL (clear)
  - t = 55.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.02 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.18 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.24 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.32 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.38 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.44 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.48 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.52 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.58 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.7 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.8 s, left: DEGRADED -> NOMINAL (clear)
  - t = 56.94 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.98 s, left: DEGRADED -> NOMINAL (clear)
  - t = 57.16 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 57.18 s, left: DEGRADED -> NOMINAL (clear)
  - t = 57.2 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 57.24 s, left: DEGRADED -> NOMINAL (clear)
  - t = 57.36 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 57.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 57.62 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 57.64 s, left: DEGRADED -> NOMINAL (clear)
  - t = 57.84 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 57.9 s, left: DEGRADED -> NOMINAL (clear)
  - t = 58.0 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 58.2 s, left: DEGRADED -> NOMINAL (clear)
  - t = 58.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 58.34 s, left: DEGRADED -> NOMINAL (clear)
  - t = 58.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 58.88 s, left: DEGRADED -> NOMINAL (clear)
  - t = 58.94 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.06 s, left: DEGRADED -> NOMINAL (clear)
  - t = 59.08 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.1 s, left: DEGRADED -> NOMINAL (clear)
  - t = 59.16 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.18 s, left: DEGRADED -> NOMINAL (clear)
  - t = 59.2 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.24 s, left: DEGRADED -> NOMINAL (clear)
  - t = 59.36 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.54 s, left: DEGRADED -> NOMINAL (clear)
  - t = 59.58 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 59.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.84 s, left: DEGRADED -> NOMINAL (clear)
  - t = 59.88 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.9 s, left: DEGRADED -> NOMINAL (clear)
  - t = 60.16 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 60.2 s, left: DEGRADED -> NOMINAL (clear)
  - t = 60.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 60.5 s, left: DEGRADED -> NOMINAL (clear)
  - t = 60.88 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.1 s, left: DEGRADED -> NOMINAL (clear)
  - t = 64.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 64.06 s, left: DEGRADED -> NOMINAL (clear)
  - t = 64.3 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 64.64 s, left: DEGRADED -> NOMINAL (clear)
  - t = 64.76 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 64.78 s, left: DEGRADED -> NOMINAL (clear)
  - t = 64.82 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 64.86 s, left: DEGRADED -> NOMINAL (clear)
  - t = 64.88 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 64.92 s, left: DEGRADED -> NOMINAL (clear)
  - t = 64.96 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 65.36 s, left: DEGRADED -> NOMINAL (clear)
  - t = 65.68 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 65.7 s, left: DEGRADED -> NOMINAL (clear)
  - t = 65.76 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 65.92 s, left: DEGRADED -> NOMINAL (clear)
  - t = 69.62 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 70.72 s, left: DEGRADED -> NOMINAL (clear)
  - t = 70.98 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 71.06 s, left: DEGRADED -> NOMINAL (clear)
  - t = 71.56 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 71.68 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: wrist: first at t = 24.1 s, 173 ticks
  - left: schedule: first at t = 43.96 s, 107 ticks
- SCOTS filter changed 2.1 % of the nominal commands.
- ServoJ commands streamed: 8922; late control ticks: 0.
- Controller replies read: {'right': 4492, 'left': 4430}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
