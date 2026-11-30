# Simulation: task swap (2026-11-30 16:55)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 40 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 47.84 s** (both tips settled within 4.3 mm of the plan's end); plan 48.2 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.6 mm, left 2.5 mm (to the task goal: right 92.8 / left 115.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.6 mm, left 5.8 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 74.0 mm, gripper 15.3 mm.
- right: min |J3| 73.2 deg (limit 15), J5 24.8 deg from singular (limit 10), max condition number 24.1 (limit 60).
- left: min |J3| 46.4 deg (limit 15), J5 38.9 deg from singular (limit 10), max condition number 25.5 (limit 60).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 16.8 s, both arms moving 13.1 s; right of way held: knife (right) 7.4 s, gripper (left) 6.4 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [434, 174, 83]
- plan t 2.9 s: gripper (left) makes way toward [435, 114, 83]
- plan t 3.3 s: knife (right) at its goal, roles released
- plan t 3.3 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 174.5 mm)
- plan t 3.3 s: knife (right) makes way toward [357, 168, 163]
- plan t 4.7 s: knife (right) makes way toward [277, 168, 162]
- plan t 8.2 s: knife (right) makes way toward [277, 168, 102]
- plan t 9.7 s: gripper (left) at its goal, roles released
- plan t 9.7 s: right of way to the **knife (right)** (closest to its target; to target: knife 106.7 mm, gripper 0.0 mm)
- plan t 9.7 s: gripper (left) makes way toward [289, 89, 80]
- plan t 11.9 s: gripper (left) makes way toward [273, 64, 55]
- plan t 13.8 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 65.9 | 46 |
| shaft - shaft (surface) | 34.6 | 20 |
| shaft - camera pole | 172.0 | 20 |
| shaft - camera | 61.4 | 20 |
| shaft - obstacle (pencil) | 45.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 271.8 | 271.9 |
| camera | 310.9 | 334.7 |
| plate | 87.5 | 49.7 |
| depth limit | 106.3 | 43.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7462; late control ticks: 0.
- Controller replies read: {'right': 3811, 'left': 3651}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
