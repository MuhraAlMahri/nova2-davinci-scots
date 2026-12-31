# Simulation: task tube_cut_free_end (2026-12-31 13:03)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 92.74 s** (both tips settled within 1.1 mm of the plan's end); plan 92.9 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.0 mm (to the task goal: right 0.5 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.4 mm, left 0.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 92.9 s, both arms moving 17.1 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2882325 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 12.3 | 4 |
| tip - tip (centres) | 22.1 | 12 |
| shaft - shaft (surface) | 12.4 | 4 |
| shaft - camera pole | 113.4 | 10 |
| shaft - camera | 45.2 | 10 |
| instrument housing, nearest (right housing-camera) | 16.6 | 10 |
| shaft - obstacle (pencil) | 19.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 171.9 | 194.6 |
| camera | 271.0 | 217.5 |
| plate | 23.2 | 32.8 |
| depth limit | 12.2 | 21.8 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 9592; late control ticks: 0.
- Controller replies read: {'right': 4796, 'left': 4796}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
