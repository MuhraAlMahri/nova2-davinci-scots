# Simulation: task margin_excision (2027-01-01 22:50)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 158.92 s** (both tips settled within 1.1 mm of the plan's end); plan 159.1 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.7 mm, left 0.0 mm (to the task goal: right 0.3 / left 0.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.7 mm, left 0.4 mm.

- Shaft offset sideways at the pivot (rcm): right 0.893 mm, left 0.923 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 159.1 s, both arms moving 24.6 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2878884 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 12.7 | 4 |
| tip - tip (centres) | 22.8 | 12 |
| shaft - shaft (surface) | 12.7 | 4 |
| shaft - camera pole | 149.2 | 10 |
| shaft - camera | 84.3 | 10 |
| instrument housing, nearest (right housing-camera) | 47.4 | 10 |
| shaft - obstacle (pencil) | 17.1 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 227.2 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 231.4 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 205.9 | 208.9 |
| camera | 273.0 | 260.3 |
| plate | 21.1 | 32.0 |
| depth limit | 10.1 | 21.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.6 % of the nominal commands.
- ServoJ commands streamed: 16212; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
