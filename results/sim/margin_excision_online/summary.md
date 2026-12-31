# Simulation: task margin_excision (2026-12-31 18:21)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (numpy); left synthesized (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 156.44 s** (both tips settled within 1.1 mm of the plan's end); plan 155.2 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.0 mm, left 0.0 mm (to the task goal: right 0.8 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.3 mm, left 0.6 mm.

- Shaft offset sideways at the pivot (rcm): right 1.179 mm, left 1.104 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 155.2 s, both arms moving 22.5 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2875702 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 13.6 | 4 |
| tip - tip (centres) | 22.4 | 12 |
| shaft - shaft (surface) | 13.2 | 4 |
| shaft - camera pole | 125.5 | 10 |
| shaft - camera | 56.0 | 10 |
| instrument housing, nearest (right housing-camera) | 38.4 | 10 |
| shaft - obstacle (pencil) | 17.1 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 265.4 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 231.4 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 206.3 | 208.9 |
| camera | 273.1 | 260.3 |
| plate | 21.1 | 31.9 |
| depth limit | 10.1 | 20.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.5 % of the nominal commands.
- ServoJ commands streamed: 15822; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
