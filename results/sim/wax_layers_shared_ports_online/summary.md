# Simulation: task wax_layers (2026-12-31 10:51)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 346.86 s** (both tips settled within 1.1 mm of the plan's end); plan 347.0 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.3 mm, left 0.0 mm (to the task goal: right 0.4 / left 0.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.3 mm, left 0.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.003 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 347.0 s, both arms moving 333.4 s; right of way held: knife (right) 0.0 s, nozzle (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2893161 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 6.9 | 4 |
| tip - tip (centres) | 21.9 | 12 |
| shaft - shaft (surface) | 6.9 | 4 |
| shaft - camera pole | 118.4 | 10 |
| shaft - camera | 43.7 | 10 |
| instrument housing, nearest (right housing-camera) | 16.5 | 10 |
| shaft - obstacle (pencil) | 42.1 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 160.5 | 184.5 |
| camera | 227.4 | 266.8 |
| plate | 46.1 | 51.3 |
| wax stand | 22.3 | 27.3 |
| depth limit | 36.1 | 41.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 35002; late control ticks: 0.
- Controller replies read: {'right': 17501, 'left': 17501}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
