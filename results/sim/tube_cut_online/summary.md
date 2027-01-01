# Simulation: task tube_cut (2027-01-01 23:16)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 111.16 s** (both tips settled within 1.1 mm of the plan's end); plan 112.3 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.0 mm (to the task goal: right 1.0 / left 0.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.5 mm, left 0.5 mm.

- Shaft offset sideways at the pivot (rcm): right 0.893 mm, left 0.923 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 112.3 s, both arms moving 28.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2881376 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 10.0 | 4 |
| tip - tip (centres) | 33.5 | 12 |
| shaft - shaft (surface) | 9.8 | 4 |
| shaft - camera pole | 145.5 | 10 |
| shaft - camera | 83.8 | 10 |
| instrument housing, nearest (right housing-camera) | 40.0 | 10 |
| shaft - obstacle (pencil) | 17.3 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (Link2-Link5, at 87.8 s; >= 20 shown as 20) | 15.7 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 220.4 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 202.8 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 173.2 | 184.0 |
| camera | 272.8 | 230.2 |
| plate | 21.3 | 41.1 |
| depth limit | 10.3 | 30.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.5 % of the nominal commands.
- ServoJ commands streamed: 11532; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
