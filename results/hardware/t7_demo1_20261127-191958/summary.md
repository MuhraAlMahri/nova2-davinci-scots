# Simulation: task t7 (2026-11-27 19:22)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t7_work forward, swap_around back; certified by plan.check)).
- **Task time: 94.52 s** (both tips settled within 4.3 mm of the plan's end); plan 94.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.8 mm (to the task goal: right 1.3 / left 2.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.5 mm, left 11.1 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 94.5 s, both arms moving 53.6 s; right of way held: knife (right) 27.0 s, gripper (left) 12.1 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [443, 111, 140]
- plan t 3.2 (swap_around (forward)) s: gripper (left) makes way toward [442, 71, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 5.1 (swap_around (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 145.1 mm)
- plan t 5.1 (swap_around (forward)) s: knife (right) makes way toward [352, 174, 140]
- plan t 6.6 (swap_around (forward)) s: knife (right) makes way toward [272, 173, 140]
- plan t 10.6 (swap_around (forward)) s: knife (right) makes way toward [352, 173, 140]
- plan t 12.4 (swap_around (forward)) s: gripper (left) at its goal, roles released
- plan t 12.7 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 74.9 mm, gripper 0.0 mm)
- plan t 12.7 (swap_around (forward)) s: gripper (left) makes way toward [358, 49, 140]
- plan t 16.3 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 17.7 (swap_around (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 55.7 mm)
- plan t 17.7 (swap_around (forward)) s: knife (right) makes way toward [418, 135, 140]
- plan t 19.7 (swap_around (forward)) s: knife (right) makes way toward [378, 135, 140]
- plan t 20.4 (swap_around (forward)) s: gripper (left) at its goal, roles released
- plan t 13.6 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 44.0 mm, gripper 21.0 mm)
- plan t 13.6 (t7_work (forward)) s: gripper (left) makes way toward [315, 59, 65]
- plan t 16.3 (t7_work (forward)) s: gripper (left) makes way toward [283, 51, 43]
- plan t 17.9 (t7_work (forward)) s: gripper (left) makes way toward [312, 51, 71]
- plan t 18.0 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 18.0 (t7_work (forward)) s: gripper (left) rejoins its route at [345, 40, 80]
- plan t 33.0 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 1.0 mm)
- plan t 33.0 (t7_work (forward)) s: knife (right) makes way toward [402, 103, 27] (slides back along its cut)
- plan t 33.1 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 33.1 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 1.0 mm, gripper 40.0 mm)
- plan t 33.1 (t7_work (forward)) s: gripper (left) makes way toward [422, 142, 140]
- plan t 33.3 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 33.4 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 39.0 mm)
- plan t 33.4 (t7_work (forward)) s: knife (right) makes way toward [402, 103, 27] (slides back along its cut)
- plan t 33.5 (t7_work (forward)) s: knife (right) makes way toward [402, 104, 27] (slides back along its cut)
- plan t 33.6 (t7_work (forward)) s: knife (right) makes way toward [402, 105, 27] (slides back along its cut)
- plan t 33.7 (t7_work (forward)) s: knife (right) makes way toward [402, 106, 27] (slides back along its cut)
- plan t 33.8 (t7_work (forward)) s: knife (right) makes way toward [402, 107, 27] (slides back along its cut)
- plan t 35.4 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 35.5 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 6.1 mm, gripper 38.3 mm)
- plan t 35.5 (t7_work (forward)) s: gripper (left) makes way toward [375, 169, 126]
- plan t 36.1 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 42.8 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 89.0 mm, gripper 21.0 mm)
- plan t 42.8 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 81]
- plan t 46.3 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 121]
- plan t 49.3 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 161]
- plan t 51.3 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 120]
- plan t 51.8 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 51.8 (t7_work (forward)) s: gripper (left) rejoins its route at [340, 90, 120]
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [358, 49, 140]
- plan t 3.6 (swap_around (back)) s: gripper (left) makes way toward [398, 50, 140]
- plan t 4.6 (swap_around (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 57.1 | 46 |
| shaft - shaft (surface) | 26.2 | 20 |
| shaft - camera pole | 154.6 | 20 |
| shaft - camera | 47.4 | 20 |
| shaft - obstacle (pencil) | 32.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 267.7 | 284.0 |
| camera | 328.7 | 333.1 |
| plate | 43.5 | 50.4 |
| depth limit | 14.8 | 14.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 10:
  - t = 27.68 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 77.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 29.08 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.76 s, left: DEGRADED -> NOMINAL (clear)
  - t = 38.64 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 39.72 s, left: DEGRADED -> NOMINAL (clear)
  - t = 40.04 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 40.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 60.34 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 66.98 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 5.1 % of the nominal commands.
- ServoJ commands streamed: 11068; late control ticks: 0.
- Controller replies read: {'right': 5619, 'left': 5449}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
