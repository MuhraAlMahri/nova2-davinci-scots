# Simulation: task wax_layers (2026-12-26 08:48)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 474.26 s** (both tips settled within 1.1 mm of the plan's end); plan 474.4 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.7 mm (to the task goal: right 0.7 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.5 mm, left 1.0 mm.

- Shaft offset sideways at the pivot (rcm): right 2.153 mm, left 1.823 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 474.4 s, both arms moving 471.3 s; right of way held: knife (right) 0.0 s, nozzle (left) 34.6 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 70.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 70.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 75.8 s: nozzle (left) at its goal, roles released
- plan t 115.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 115.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 122.0 s: nozzle (left) at its goal, roles released
- plan t 227.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 227.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 233.0 s: nozzle (left) at its goal, roles released
- plan t 267.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 268.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 273.8 s: nozzle (left) at its goal, roles released
- plan t 311.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 311.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 311.5 s: nozzle (left) at its goal, roles released
- plan t 379.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 379.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 385.3 s: nozzle (left) at its goal, roles released
- plan t 422.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 422.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 427.6 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.8 | 20 |
| tip - tip (centres) | 32.2 | 28 |
| shaft - shaft (surface) | 23.0 | 7 |
| shaft - camera pole | 84.6 | 10 |
| shaft - camera | 36.0 | 10 |
| instrument housing, nearest (right housing-camera) | 26.3 | 10 |
| shaft - obstacle (pencil) | 39.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.1 | 165.3 |
| camera | 222.8 | 251.0 |
| plate | 46.1 | 43.7 |
| wax stand | 22.3 | 20.6 |
| depth limit | 36.1 | 33.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 47742; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
