# Simulation: task rope_cut (2026-12-26 14:26)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 27.9 s** (both tips settled within 1.1 mm of the plan's end); plan 29.0 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.0 mm (to the task goal: right 0.4 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.3 mm, left 0.3 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 29.0 s, both arms moving 8.5 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2759568 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 30.6 | 20 |
| tip - tip (centres) | 44.8 | 28 |
| shaft - shaft (surface) | 30.6 | 7 |
| shaft - camera pole | 143.4 | 10 |
| shaft - camera | 69.3 | 10 |
| instrument housing, nearest (right housing-camera) | 64.2 | 10 |
| shaft - obstacle (pencil) | 18.3 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.0 | 212.0 |
| camera | 204.8 | 199.8 |
| plate | 22.3 | 78.1 |
| depth limit | 11.3 | 67.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 3202; late control ticks: 0.
- Controller replies read: {'right': 1601, 'left': 1601}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
