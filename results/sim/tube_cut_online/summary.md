# Simulation: task tube_cut (2026-12-30 13:19)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 107.9 s** (both tips settled within 1.1 mm of the plan's end); plan 109.0 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.0 mm (to the task goal: right 0.4 / left 0.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.2 mm, left 0.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 109.0 s, both arms moving 26.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2864467 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 6.3 | 4 |
| tip - tip (centres) | 20.4 | 12 |
| shaft - shaft (surface) | 6.3 | 7 |
| shaft - camera pole | 62.6 | 10 |
| shaft - camera | 16.5 | 10 |
| instrument housing, nearest (right housing-camera) | 0.0 | 10 |
| shaft - obstacle (pencil) | 17.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 172.2 | 185.5 |
| camera | 273.3 | 231.1 |
| plate | 21.7 | 41.9 |
| depth limit | 10.7 | 30.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 11202; late control ticks: 0.
- Controller replies read: {'right': 5601, 'left': 5601}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
