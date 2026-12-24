# Simulation: task wax_layers (2026-12-24 18:25)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 580.0 s** (both tips settled within 1.1 mm of the plan's end); plan 580.0 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 0.8 mm (to the task goal: right 0.8 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.8 mm, left 1.8 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 580.0 s, both arms moving 532.0 s; right of way held: knife (right) 66.0 s, nozzle (left) 80.6 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 39.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 39.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 40.3 s: nozzle (left) at its goal, roles released
- plan t 76.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 76.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 82.0 s: nozzle (left) at its goal, roles released
- plan t 119.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 120.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 125.1 s: nozzle (left) at its goal, roles released
- plan t 162.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 162.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 162.5 s: nozzle (left) at its goal, roles released
- plan t 168.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 168.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 180.7 s: right of way to the **nozzle (left)** (flip)
- plan t 180.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 183.7 s: right of way to the **knife (right)** (flip)
- plan t 183.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 186.9 s: right of way to the **nozzle (left)** (flip)
- plan t 187.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 207.1 s: right of way to the **knife (right)** (flip)
- plan t 207.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 224.6 s: knife (right) at its goal, roles released
- plan t 249.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 249.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 249.9 s: nozzle (left) at its goal, roles released
- plan t 286.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 286.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 291.3 s: nozzle (left) at its goal, roles released
- plan t 326.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 326.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 331.2 s: nozzle (left) at its goal, roles released
- plan t 366.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 366.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 367.3 s: nozzle (left) at its goal, roles released
- plan t 373.1 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 373.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 385.3 s: right of way to the **nozzle (left)** (flip)
- plan t 385.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 388.3 s: right of way to the **knife (right)** (flip)
- plan t 388.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 391.4 s: right of way to the **nozzle (left)** (flip)
- plan t 391.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 411.8 s: right of way to the **knife (right)** (flip)
- plan t 411.9 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 429.4 s: knife (right) at its goal, roles released
- plan t 454.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 454.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 455.3 s: nozzle (left) at its goal, roles released
- plan t 490.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 490.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 496.1 s: nozzle (left) at its goal, roles released
- plan t 530.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 530.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 535.9 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.8 | 20 |
| tip - tip (centres) | 32.2 | 28 |
| shaft - shaft (surface) | 23.1 | 7 |
| shaft - camera pole | 79.4 | 10 |
| shaft - camera | 27.1 | 10 |
| instrument housing, nearest (right housing-camera) | 18.0 | 10 |
| shaft - obstacle (pencil) | 40.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.2 | 166.6 |
| camera | 223.7 | 252.2 |
| plate | 47.1 | 44.2 |
| wax stand | 23.1 | 20.2 |
| depth limit | 37.1 | 34.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.5 % of the nominal commands.
- ServoJ commands streamed: 58122; late control ticks: 61.
- Controller replies read: {'right': 29061, 'left': 29061}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
