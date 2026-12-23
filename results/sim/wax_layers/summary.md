# Simulation: task wax_layers (2026-12-23 14:21)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 116.64 s** (both tips settled within 4.3 mm of the plan's end); plan 116.5 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.7 mm (to the task goal: right 1.2 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 8.3 mm, left 11.4 mm.

- Shaft offset sideways at the pivot (rcm): right 1.804 mm, left 1.733 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 116.5 s, both arms moving 107.8 s; right of way held: knife (right) 5.4 s, nozzle (left) 20.4 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 65862 pairs certified, 550 refused.

- plan t 7.4 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 21.0 mm)
- plan t 7.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 8.6 s: nozzle (left) at its goal, roles released
- plan t 15.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 26.0 mm, gripper 40.0 mm)
- plan t 15.1 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 16.0 s: knife (right) at its goal, roles released
- plan t 16.0 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 57.7 mm)
- plan t 16.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 18.6 s: nozzle (left) at its goal, roles released
- plan t 25.5 s: right of way to the **knife (right)** (closest to its target; to target: knife 26.0 mm, gripper 40.0 mm)
- plan t 25.5 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 26.4 s: knife (right) at its goal, roles released
- plan t 26.4 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 57.7 mm)
- plan t 26.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 29.0 s: nozzle (left) at its goal, roles released
- plan t 37.1 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 109.9 mm, gripper 9.0 mm)
- plan t 37.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 37.9 s: nozzle (left) at its goal, roles released
- plan t 45.4 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 9.0 mm)
- plan t 45.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 46.2 s: nozzle (left) at its goal, roles released
- plan t 52.6 s: right of way to the **knife (right)** (closest to its target; to target: knife 26.0 mm, gripper 40.0 mm)
- plan t 52.6 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 53.5 s: knife (right) at its goal, roles released
- plan t 53.5 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 57.7 mm)
- plan t 53.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 56.1 s: nozzle (left) at its goal, roles released
- plan t 63.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 26.0 mm, gripper 40.0 mm)
- plan t 63.0 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 63.9 s: knife (right) at its goal, roles released
- plan t 63.9 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 57.7 mm)
- plan t 63.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 66.5 s: nozzle (left) at its goal, roles released
- plan t 74.6 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 109.9 mm, gripper 9.0 mm)
- plan t 74.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 75.4 s: nozzle (left) at its goal, roles released
- plan t 82.9 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 13.0 mm)
- plan t 82.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 83.7 s: nozzle (left) at its goal, roles released
- plan t 90.2 s: right of way to the **knife (right)** (closest to its target; to target: knife 26.0 mm, gripper 40.0 mm)
- plan t 90.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 91.1 s: knife (right) at its goal, roles released
- plan t 91.1 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 57.7 mm)
- plan t 91.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 93.7 s: nozzle (left) at its goal, roles released
- plan t 101.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 26.0 mm, gripper 40.0 mm)
- plan t 101.0 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 101.9 s: knife (right) at its goal, roles released
- plan t 101.9 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 94.1 mm, gripper 57.7 mm)
- plan t 101.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 104.5 s: nozzle (left) at its goal, roles released
- plan t 113.1 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 74.8 mm, gripper 1.0 mm)
- plan t 113.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 113.5 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 28.4 | 20 |
| tip - tip (centres) | 42.2 | 28 |
| shaft - shaft (surface) | 28.4 | 7 |
| shaft - camera pole | 82.5 | 10 |
| shaft - camera | 35.5 | 10 |
| instrument housing, nearest (right housing-camera) | 28.4 | 10 |
| shaft - obstacle (pencil) | 42.6 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 131.5 | 164.1 |
| camera | 221.3 | 262.3 |
| plate | 46.6 | 51.1 |
| wax stand | 22.6 | 27.1 |
| depth limit | 36.6 | 41.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 9.0 % of the nominal commands.
- ServoJ commands streamed: 11994; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
