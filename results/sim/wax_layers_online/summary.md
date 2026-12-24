# Simulation: task wax_layers (2026-12-24 22:20)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 464.38 s** (both tips settled within 1.1 mm of the plan's end); plan 463.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.8 mm (to the task goal: right 0.5 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.8 mm, left 1.3 mm.

- Shaft offset sideways at the pivot (rcm): right 2.153 mm, left 1.823 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 463.5 s, both arms moving 460.2 s; right of way held: knife (right) 0.0 s, nozzle (left) 35.9 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 68.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 68.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 73.9 s: nozzle (left) at its goal, roles released
- plan t 111.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 111.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 117.5 s: nozzle (left) at its goal, roles released
- plan t 187.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 188.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 188.5 s: nozzle (left) at its goal, roles released
- plan t 220.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 220.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 225.7 s: nozzle (left) at its goal, roles released
- plan t 261.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 261.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 267.5 s: nozzle (left) at its goal, roles released
- plan t 368.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 368.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 375.0 s: nozzle (left) at its goal, roles released
- plan t 411.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 411.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 417.0 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.5 | 20 |
| tip - tip (centres) | 31.6 | 28 |
| shaft - shaft (surface) | 22.6 | 7 |
| shaft - camera pole | 84.9 | 10 |
| shaft - camera | 39.2 | 10 |
| instrument housing, nearest (right housing-camera) | 24.0 | 10 |
| shaft - obstacle (pencil) | 39.4 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.4 | 165.4 |
| camera | 223.5 | 252.1 |
| plate | 43.4 | 43.8 |
| wax stand | 19.4 | 20.5 |
| depth limit | 33.4 | 33.8 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 46652; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
