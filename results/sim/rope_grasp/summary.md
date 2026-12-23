# Simulation: task rope_grasp (2026-12-17 14:56)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 2.7 s** (both tips settled within 4.3 mm of the plan's end); plan 6.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.1 mm (to the task goal: right 0.4 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.0 mm, left 3.6 mm.

- Shaft offset sideways at the pivot (rcm): right 1.48 mm, left 1.37 mm at most (specification <= 5 mm).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 6.5 s, both arms moving 0.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 93.7 | 20 |
| tip - tip (centres) | 101.7 | 28 |
| shaft - shaft (surface) | 93.7 | 7 |
| shaft - camera pole | 141.2 | 7 |
| shaft - camera | 68.7 | 7 |
| instrument housing, nearest (left housing-camera) | 100.3 | 7 |
| shaft - obstacle (pencil) | 19.8 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.1 | 211.4 |
| camera | 204.8 | 247.8 |
| plate | 113.0 | 53.0 |
| box bottom | 134.5 | 62.0 |
| box wall front | 116.6 | 27.9 |
| box wall back | 100.4 | 27.5 |
| box wall knife side | 100.4 | 44.4 |
| box wall gripper side | 127.7 | 23.8 |
| depth limit | 103.0 | 43.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 2.1 % of the nominal commands.
- ServoJ commands streamed: 954; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
