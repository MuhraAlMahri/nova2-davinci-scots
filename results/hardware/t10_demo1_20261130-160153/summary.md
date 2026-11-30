# Simulation: task t10 (2026-11-30 16:04)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t10_work forward, swap_around back; certified by plan.check)).
- **Task time: None s** (both tips settled within 4.3 mm of the plan's end); plan 80.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 89.6 mm, left 113.8 mm (to the task goal: right 89.8 / left 113.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.0 mm, left 22.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 80.1 s, both arms moving 55.2 s; right of way held: knife (right) 25.0 s, gripper (left) 10.0 s.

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
- plan t 12.6 (t10_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 12.6 (t10_work (forward)) s: regrip
- plan t 22.1 (t10_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 22.1 (t10_work (forward)) s: gripper (left) makes way toward [331, 9, 45] (lets go of the sponge: no spot stays clear of the knife long enough)
- plan t 22.1 (t10_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 32.0 mm, gripper 21.0 mm)
- plan t 22.1 (t10_work (forward)) s: gripper (left) makes way toward [331, 49, 104]
- plan t 25.3 (t10_work (forward)) s: knife (right) at its goal, roles released
- plan t 25.3 (t10_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 89.0 mm, gripper 30.4 mm)
- plan t 25.3 (t10_work (forward)) s: gripper (left) makes way toward [328, 45, 115]
- plan t 34.0 (t10_work (forward)) s: gripper (left) makes way toward [368, 45, 114]
- plan t 34.3 (t10_work (forward)) s: knife (right) at its goal, roles released
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [358, 49, 140]
- plan t 3.6 (swap_around (back)) s: gripper (left) makes way toward [398, 50, 140]
- plan t 4.6 (swap_around (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 60.7 | 46 |
| shaft - shaft (surface) | 28.1 | 20 |
| shaft - camera pole | 154.5 | 20 |
| shaft - camera | 47.4 | 20 |
| shaft - obstacle (pencil) | 32.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 267.5 | 284.5 |
| camera | 328.7 | 337.6 |
| plate | 42.1 | 97.0 |
| depth limit | 15.7 | 14.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 9:
  - t = 27.68 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 59.46 s, right: DEGRADED -> NOMINAL (clear)
  - t = 28.78 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 46.24 s, left: DEGRADED -> NOMINAL (clear)
  - t = 61.54 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 64.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 65.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 65.94 s, left: DEGRADED -> NOMINAL (clear)
  - t = 67.96 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
- Monitor failures: 1:
  - left: schedule: first at t = 67.96 s, 782 ticks
- SCOTS filter changed 15.1 % of the nominal commands.
- ServoJ commands streamed: 8908; late control ticks: 0.
- Controller replies read: {'right': 4418, 'left': 4490}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
