# Simulation: task rope_cut (2026-12-24 16:33)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 28.78 s** (both tips settled within 1.1 mm of the plan's end); plan 29.8 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 0.7 mm (to the task goal: right 0.8 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.1 mm, left 1.4 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 29.8 s, both arms moving 9.2 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2759568 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 31.6 | 20 |
| tip - tip (centres) | 43.0 | 28 |
| shaft - shaft (surface) | 31.6 | 7 |
| shaft - camera pole | 143.4 | 10 |
| shaft - camera | 69.4 | 10 |
| instrument housing, nearest (right housing-camera) | 64.7 | 10 |
| shaft - obstacle (pencil) | 19.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.1 | 212.4 |
| camera | 204.8 | 200.5 |
| plate | 23.2 | 78.5 |
| depth limit | 12.2 | 67.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 3282; late control ticks: 0.
- Controller replies read: {'right': 1641, 'left': 1641}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
