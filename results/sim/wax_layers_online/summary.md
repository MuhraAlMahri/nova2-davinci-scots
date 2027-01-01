# Simulation: task wax_layers (2027-01-01 14:45)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: None s** (both tips settled within 1.1 mm of the plan's end); plan 348.3 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 0.4 mm (to the task goal: right 1.0 / left 0.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.4 mm, left 0.7 mm.

- Shaft offset sideways at the pivot (rcm): right 1.179 mm, left 1.16 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 348.3 s, both arms moving 344.8 s; right of way held: knife (right) 0.0 s, nozzle (left) 0.6 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2893395 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 87.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 87.8 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 88.3 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 6.4 | 4 |
| tip - tip (centres) | 19.6 | 12 |
| shaft - shaft (surface) | 8.5 | 4 |
| shaft - camera pole | 137.4 | 10 |
| shaft - camera | 73.2 | 10 |
| instrument housing, nearest (right housing-camera) | 40.0 | 10 |
| shaft - obstacle (pencil) | 41.3 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (Link2-Link5, at 11.3 s; >= 20 shown as 20) | 16.2 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 216.2 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 181.5 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 159.7 | 183.6 |
| camera | 226.2 | 265.6 |
| plate | 45.3 | 50.8 |
| wax stand | 21.3 | 26.8 |
| depth limit | 35.3 | 40.8 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 35132; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
