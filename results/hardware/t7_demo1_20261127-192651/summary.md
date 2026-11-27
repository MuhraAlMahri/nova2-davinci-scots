# Simulation: task t7 (2026-11-27 19:30)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t7_work forward, swap_around back; certified by plan.check)).
- **Task time: 92.8 s** (both tips settled within 4.3 mm of the plan's end); plan 93.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 2.1 mm (to the task goal: right 1.2 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.5 mm, left 10.0 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 93.0 s, both arms moving 52.0 s; right of way held: knife (right) 26.2 s, gripper (left) 10.0 s.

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
- plan t 13.4 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 44.0 mm, gripper 21.0 mm)
- plan t 13.4 (t7_work (forward)) s: gripper (left) makes way toward [312, 59, 65]
- plan t 16.1 (t7_work (forward)) s: gripper (left) makes way toward [280, 51, 43]
- plan t 17.7 (t7_work (forward)) s: gripper (left) makes way toward [309, 51, 71]
- plan t 17.8 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 17.8 (t7_work (forward)) s: gripper (left) rejoins its route at [345, 40, 80]
- plan t 41.3 (t7_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 89.0 mm, gripper 21.0 mm)
- plan t 41.3 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 81]
- plan t 44.8 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 121]
- plan t 47.8 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 161]
- plan t 49.8 (t7_work (forward)) s: gripper (left) makes way toward [439, 112, 120]
- plan t 50.3 (t7_work (forward)) s: knife (right) at its goal, roles released
- plan t 50.3 (t7_work (forward)) s: gripper (left) rejoins its route at [340, 90, 120]
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [358, 49, 140]
- plan t 3.6 (swap_around (back)) s: gripper (left) makes way toward [398, 50, 140]
- plan t 4.6 (swap_around (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 59.0 | 46 |
| shaft - shaft (surface) | 27.2 | 20 |
| shaft - camera pole | 154.5 | 20 |
| shaft - camera | 47.4 | 20 |
| shaft - obstacle (pencil) | 32.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 267.4 | 283.7 |
| camera | 328.7 | 333.1 |
| plate | 43.1 | 49.9 |
| depth limit | 15.3 | 14.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 10:
  - t = 27.74 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 75.46 s, right: DEGRADED -> NOMINAL (clear)
  - t = 28.88 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.56 s, left: DEGRADED -> NOMINAL (clear)
  - t = 38.44 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 39.32 s, left: DEGRADED -> NOMINAL (clear)
  - t = 39.92 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 40.36 s, left: DEGRADED -> NOMINAL (clear)
  - t = 58.76 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 65.44 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 4.6 % of the nominal commands.
- ServoJ commands streamed: 11926; late control ticks: 0.
- Controller replies read: {'right': 6017, 'left': 5909}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
