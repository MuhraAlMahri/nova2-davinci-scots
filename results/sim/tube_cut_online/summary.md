# Simulation: task tube_cut (2026-12-31 17:36)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (numpy); left synthesized (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 112.34 s** (both tips settled within 1.1 mm of the plan's end); plan 113.4 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.1 mm (to the task goal: right 1.0 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.6 mm, left 1.0 mm.

- Shaft offset sideways at the pivot (rcm): right 1.179 mm, left 1.104 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 113.4 s, both arms moving 29.8 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2879405 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 7.4 | 4 |
| tip - tip (centres) | 16.5 | 12 |
| shaft - shaft (surface) | 7.3 | 4 |
| shaft - camera pole | 123.4 | 10 |
| shaft - camera | 56.0 | 10 |
| instrument housing, nearest (right housing-camera) | 32.0 | 10 |
| shaft - obstacle (pencil) | 17.3 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 262.1 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 205.6 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 172.4 | 184.4 |
| camera | 272.4 | 230.7 |
| plate | 21.3 | 40.6 |
| depth limit | 10.3 | 29.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 11642; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
