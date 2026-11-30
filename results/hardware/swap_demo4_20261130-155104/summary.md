# Simulation: task swap (2026-11-30 15:53)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 36 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 55.1 s** (both tips settled within 4.3 mm of the plan's end); plan 55.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 0.8 mm (to the task goal: right 91.7 / left 113.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.4 mm, left 3.0 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 74.0 mm, gripper 17.5 mm.
- right: min |J3| 73.1 deg (limit 15), J5 24.8 deg from singular (limit 10), max condition number 24.1 (limit 60).
- left: min |J3| 47.1 deg (limit 15), J5 39.3 deg from singular (limit 10), max condition number 25.2 (limit 60).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 19.3 s, both arms moving 16.9 s; right of way held: knife (right) 9.5 s, gripper (left) 7.4 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [434, 174, 83]
- plan t 2.9 s: gripper (left) makes way toward [435, 114, 83]
- plan t 4.6 s: knife (right) at its goal, roles released
- plan t 4.6 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 165.5 mm)
- plan t 4.6 s: knife (right) makes way toward [360, 173, 160]
- plan t 6.1 s: knife (right) makes way toward [280, 173, 160]
- plan t 10.1 s: knife (right) makes way toward [281, 173, 120]
- plan t 12.0 s: gripper (left) at its goal, roles released
- plan t 12.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 102.6 mm, gripper 0.0 mm)
- plan t 12.1 s: gripper (left) makes way toward [289, 89, 80]
- plan t 15.1 s: gripper (left) makes way toward [289, 49, 81]
- plan t 17.0 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 68.7 | 46 |
| shaft - shaft (surface) | 37.7 | 20 |
| shaft - camera pole | 168.7 | 20 |
| shaft - camera | 58.7 | 20 |
| shaft - obstacle (pencil) | 46.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 267.2 | 274.0 |
| camera | 310.6 | 336.8 |
| plate | 91.3 | 50.7 |
| depth limit | 111.0 | 54.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 8000; late control ticks: 0.
- Controller replies read: {'right': 4057, 'left': 3943}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
