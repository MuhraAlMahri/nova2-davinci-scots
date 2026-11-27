# Simulation: task t7 (2026-11-27 19:46)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t7_work forward, swap_around back; certified by plan.check)).
- **Task time: 100.42 s** (both tips settled within 4.3 mm of the plan's end); plan 100.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 2.2 mm (to the task goal: right 1.1 / left 2.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.1 mm, left 10.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 100.5 s, both arms moving 63.8 s; right of way held: knife (right) 27.1 s, gripper (left) 17.9 s.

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
- plan t 13.3 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 44.0 mm, gripper 21.0 mm)
- plan t 13.3 (t7_work (forward)) s: gripper (left) makes way toward [309, 59, 65]
- plan t 16.0 (t7_work (forward)) s: gripper (left) makes way toward [277, 51, 43]
- plan t 17.6 (t7_work (forward)) s: gripper (left) makes way toward [306, 51, 71]
- plan t 17.7 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 19.0 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 60.2 mm)
- plan t 19.0 (t7_work (forward)) s: knife (right) makes way toward [396, 103, 27] (slides back along its cut)
- plan t 19.1 (t7_work (forward)) s: knife (right) makes way toward [396, 104, 27] (slides back along its cut)
- plan t 19.2 (t7_work (forward)) s: knife (right) makes way toward [396, 105, 27] (slides back along its cut)
- plan t 19.3 (t7_work (forward)) s: knife (right) makes way toward [396, 106, 27] (slides back along its cut)
- plan t 19.4 (t7_work (forward)) s: knife (right) makes way toward [396, 107, 27] (slides back along its cut)
- plan t 23.4 (t7_work (forward)) s: knife (right) makes way toward [425, 119, 51]
- plan t 23.5 (t7_work (forward)) s: knife (right) makes way toward [396, 107, 27] (slides back along its cut)
- plan t 23.7 (t7_work (forward)) s: knife (right) makes way toward [425, 120, 51]
- plan t 23.9 (t7_work (forward)) s: knife (right) makes way toward [396, 107, 27] (slides back along its cut)
- plan t 24.1 (t7_work (forward)) s: knife (right) makes way toward [425, 121, 51]
- plan t 24.3 (t7_work (forward)) s: knife (right) makes way toward [396, 107, 27] (slides back along its cut)
- plan t 24.5 (t7_work (forward)) s: knife (right) makes way toward [425, 122, 51]
- plan t 24.7 (t7_work (forward)) s: knife (right) makes way toward [396, 107, 27] (slides back along its cut)
- plan t 24.8 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 38.7 (t7_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 40.0 mm)
- plan t 38.7 (t7_work (forward)) s: knife (right) makes way toward [396, 103, 27] (slides back along its cut)
- plan t 38.8 (t7_work (forward)) s: knife (right) makes way toward [396, 104, 27] (slides back along its cut)
- plan t 38.9 (t7_work (forward)) s: knife (right) makes way toward [396, 105, 27] (slides back along its cut)
- plan t 39.0 (t7_work (forward)) s: knife (right) makes way toward [396, 106, 27] (slides back along its cut)
- plan t 39.1 (t7_work (forward)) s: knife (right) makes way toward [396, 107, 27] (slides back along its cut)
- plan t 40.8 (t7_work (forward)) s: gripper (left) at its goal, roles released
- plan t 40.9 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 9.0 mm, gripper 38.3 mm)
- plan t 40.9 (t7_work (forward)) s: gripper (left) makes way toward [376, 169, 126]
- plan t 41.8 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 48.8 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 89.0 mm, gripper 21.0 mm)
- plan t 48.8 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 81]
- plan t 52.3 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 121]
- plan t 55.3 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 161]
- plan t 57.3 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 120]
- plan t 57.8 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 57.8 (t7_work (forward)) s: gripper (left) rejoins its route at [340, 90, 120]
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [358, 49, 140]
- plan t 3.6 (swap_around (back)) s: gripper (left) makes way toward [398, 50, 140]
- plan t 4.6 (swap_around (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 59.6 | 46 |
| shaft - shaft (surface) | 25.4 | 20 |
| shaft - camera pole | 154.6 | 20 |
| shaft - camera | 47.4 | 20 |
| shaft - obstacle (pencil) | 32.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 267.7 | 283.9 |
| camera | 328.7 | 332.7 |
| plate | 43.6 | 50.6 |
| depth limit | 14.7 | 14.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 10:
  - t = 27.7 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 83.06 s, right: DEGRADED -> NOMINAL (clear)
  - t = 28.78 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.46 s, left: DEGRADED -> NOMINAL (clear)
  - t = 38.34 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 39.12 s, left: DEGRADED -> NOMINAL (clear)
  - t = 40.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 47.34 s, left: DEGRADED -> NOMINAL (clear)
  - t = 66.34 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 72.98 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 6.8 % of the nominal commands.
- ServoJ commands streamed: 12684; late control ticks: 0.
- Controller replies read: {'right': 6396, 'left': 6288}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
