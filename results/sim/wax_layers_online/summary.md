# Simulation: task wax_layers (2027-01-01 00:42)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (numpy); left synthesized (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 357.58 s** (both tips settled within 1.1 mm of the plan's end); plan 357.7 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.2 mm (to the task goal: right 0.5 / left 0.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.9 mm, left 0.8 mm.

- Shaft offset sideways at the pivot (rcm): right 1.179 mm, left 1.16 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 357.7 s, both arms moving 355.8 s; right of way held: knife (right) 0.0 s, nozzle (left) 0.3 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2890728 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 89.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 89.3 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 89.5 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 7.6 | 4 |
| tip - tip (centres) | 20.1 | 12 |
| shaft - shaft (surface) | 8.0 | 4 |
| shaft - camera pole | 117.2 | 10 |
| shaft - camera | 42.8 | 10 |
| instrument housing, nearest (right housing-camera) | 12.0 | 10 |
| shaft - obstacle (pencil) | 42.2 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (Link2-Link5, at 11.3 s; >= 20 shown as 20) | 16.2 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 255.7 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 181.5 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 160.0 | 183.9 |
| camera | 227.2 | 265.3 |
| plate | 46.2 | 50.5 |
| wax stand | 22.2 | 26.5 |
| depth limit | 36.2 | 40.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 36072; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
