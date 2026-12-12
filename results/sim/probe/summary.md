# Simulation: task probe (2026-12-12 00:31)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 119.78 s** (both tips settled within 4.3 mm of the plan's end); plan 33.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.5 mm, left 1.3 mm (to the task goal: right 1.2 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.0 mm, left 4.0 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 33.5 s, both arms moving 10.8 s; right of way held: knife (right) 2.0 s, gripper (left) 0.0 s.

- plan t 6.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 6.1 s: gripper (left) makes way toward [417, 174, 176]
- plan t 6.6 s: knife (right) at its goal, roles released
- plan t 13.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 13.1 s: gripper (left) makes way toward [417, 189, 176]
- plan t 13.6 s: knife (right) at its goal, roles released
- plan t 20.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 20.1 s: gripper (left) makes way toward [406, 174, 190]
- plan t 20.6 s: knife (right) at its goal, roles released
- plan t 27.1 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.4 mm, gripper 0.0 mm)
- plan t 27.1 s: gripper (left) makes way toward [406, 159, 190]
- plan t 27.6 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 74.0 | 20 |
| tip - tip (centres) | 82.0 | 28 |
| shaft - shaft (surface) | 74.0 | 7 |
| shaft - camera pole | 117.4 | 7 |
| shaft - camera | 17.3 | 7 |
| shaft - obstacle (pencil) | 18.6 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 164.1 | 131.8 |
| camera | 204.8 | 199.1 |
| plate | 22.6 | 96.6 |
| depth limit | 12.6 | 86.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 2.5 % of the nominal commands.
- ServoJ commands streamed: 12364; late control ticks: 0.
- Controller replies read: {'right': 6182, 'left': 6182}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
