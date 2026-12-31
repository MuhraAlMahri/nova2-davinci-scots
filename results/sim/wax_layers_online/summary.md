# Simulation: task wax_layers (2026-12-31 11:34)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 351.76 s** (both tips settled within 1.1 mm of the plan's end); plan 351.9 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.0 mm (to the task goal: right 0.7 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.4 mm, left 0.3 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.003 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 351.9 s, both arms moving 338.4 s; right of way held: knife (right) 0.0 s, nozzle (left) 1.1 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2893161 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 281.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 281.5 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 282.1 s: nozzle (left) at its goal, roles released
- plan t 313.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 313.2 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 313.5 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 6.9 | 4 |
| tip - tip (centres) | 20.9 | 12 |
| shaft - shaft (surface) | 6.9 | 4 |
| shaft - camera pole | 118.4 | 10 |
| shaft - camera | 43.7 | 10 |
| instrument housing, nearest (right housing-camera) | 16.5 | 10 |
| shaft - obstacle (pencil) | 42.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 160.7 | 184.5 |
| camera | 227.6 | 266.8 |
| plate | 46.9 | 51.3 |
| wax stand | 22.9 | 27.3 |
| depth limit | 36.9 | 41.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 35492; late control ticks: 0.
- Controller replies read: {'right': 17746, 'left': 17746}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
