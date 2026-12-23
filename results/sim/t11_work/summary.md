# Simulation: task t11_work (2026-12-01 11:28)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 62.38 s** (both tips settled within 4.3 mm of the plan's end); plan 17.6 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 0.8 mm (to the task goal: right 1.4 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.8 mm, left 4.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 17.6 s, both arms moving 9.3 s; right of way held: knife (right) 0.3 s, gripper (left) 0.0 s.

- plan t 7.0 s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.0 s: regrip
- plan t 12.0 s: cut_ends
- plan t 13.3 s: right of way to the **knife (right)** (closest to its target; to target: knife 9.0 mm, gripper 105.2 mm)
- plan t 13.3 s: gripper (left) makes way toward [273, 43, 42]
- plan t 13.6 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 30.9 | 20 |
| tip - tip (centres) | 45.6 | 28 |
| shaft - shaft (surface) | 26.9 | 20 |
| shaft - camera pole | 163.7 | 20 |
| shaft - camera | 51.3 | 20 |
| shaft - obstacle (pencil) | 28.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 299.7 | 356.1 |
| camera | 346.5 | 381.9 |
| plate | 47.1 | 96.5 |
| plate sponge | 105.5 | 154.9 |
| depth limit | 16.0 | 17.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 6640; late control ticks: 0.
- Controller replies read: {'right': 3320, 'left': 3320}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
