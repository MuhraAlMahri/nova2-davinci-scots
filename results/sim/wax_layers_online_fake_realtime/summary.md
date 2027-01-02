# Simulation: task wax_layers (2027-01-02 12:27)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 365.16 s** (both tips settled within 1.1 mm of the plan's end); plan 365.3 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 0.0 mm (to the task goal: right 0.8 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.2 mm, left 0.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 365.3 s, both arms moving 331.0 s; right of way held: knife (right) 0.0 s, nozzle (left) 3.3 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2893395 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 58.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 59.0 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 59.5 s: nozzle (left) at its goal, roles released
- plan t 91.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 91.2 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 91.6 s: nozzle (left) at its goal, roles released
- plan t 176.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 177.0 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 177.4 s: nozzle (left) at its goal, roles released
- plan t 208.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 208.8 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 209.2 s: nozzle (left) at its goal, roles released
- plan t 294.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 294.6 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 295.1 s: nozzle (left) at its goal, roles released
- plan t 325.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 325.7 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 326.2 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 8.8 | 4 |
| tip - tip (centres) | 21.5 | 12 |
| shaft - shaft (surface) | 9.3 | 4 |
| shaft - camera pole | 137.3 | 10 |
| shaft - camera | 73.8 | 10 |
| instrument housing, nearest (right housing-camera) | 40.0 | 10 |
| shaft - obstacle (pencil) | 42.7 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (Link2-Link5, at 11.4 s; >= 20 shown as 20) | 16.1 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 217.1 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 185.3 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 160.7 | 184.0 |
| camera | 227.6 | 266.8 |
| plate | 46.7 | 51.2 |
| wax stand | 22.7 | 27.2 |
| depth limit | 36.7 | 41.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 36832; late control ticks: 0.
- Controller replies read: {'right': 18416, 'left': 18416}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
