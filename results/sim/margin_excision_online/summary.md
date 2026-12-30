# Simulation: task margin_excision (2026-12-31 00:06)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 125.66 s** (both tips settled within 1.1 mm of the plan's end); plan 125.8 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.0 mm (to the task goal: right 0.2 / left 0.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.4 mm, left 0.1 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 125.8 s, both arms moving 8.2 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2881708 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 15.3 | 4 |
| tip - tip (centres) | 27.4 | 12 |
| shaft - shaft (surface) | 15.2 | 4 |
| shaft - camera pole | 126.9 | 10 |
| shaft - camera | 57.1 | 10 |
| instrument housing, nearest (right housing-camera) | 24.3 | 10 |
| shaft - obstacle (pencil) | 17.5 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 206.7 | 209.0 |
| camera | 273.7 | 260.3 |
| plate | 21.5 | 32.9 |
| depth limit | 10.5 | 21.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 12882; late control ticks: 0.
- Controller replies read: {'right': 6441, 'left': 6441}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
