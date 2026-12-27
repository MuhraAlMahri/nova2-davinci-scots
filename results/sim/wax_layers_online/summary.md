# Simulation: task wax_layers (2026-12-27 22:49)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: None s** (both tips settled within 1.1 mm of the plan's end); plan 404.1 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 1.2 mm (to the task goal: right 0.4 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.2 mm, left 1.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 404.1 s, both arms moving 391.0 s; right of way held: knife (right) 0.0 s, nozzle (left) 26.5 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 15.0 mm apart; 2.5 mm cells; 2788593 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 59.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 59.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 63.4 s: nozzle (left) at its goal, roles released
- plan t 96.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 96.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 100.2 s: nozzle (left) at its goal, roles released
- plan t 188.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 188.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 193.1 s: nozzle (left) at its goal, roles released
- plan t 225.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 225.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 229.5 s: nozzle (left) at its goal, roles released
- plan t 318.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 318.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 323.0 s: nozzle (left) at its goal, roles released
- plan t 357.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 358.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 362.4 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 18.2 | 15 |
| tip - tip (centres) | 27.2 | 23 |
| shaft - shaft (surface) | 18.5 | 7 |
| shaft - camera pole | 87.4 | 10 |
| shaft - camera | 39.1 | 10 |
| instrument housing, nearest (right housing-camera) | 27.3 | 10 |
| shaft - obstacle (pencil) | 43.1 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.6 | 165.5 |
| camera | 223.6 | 260.4 |
| plate | 47.1 | 49.8 |
| wax stand | 23.1 | 25.8 |
| depth limit | 37.1 | 39.8 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 40120; late control ticks: 88.
- Controller replies read: {'right': 20060, 'left': 20060}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
