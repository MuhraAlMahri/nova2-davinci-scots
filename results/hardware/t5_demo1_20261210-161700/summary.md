# Simulation: task t5 (2026-12-10 16:17)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: None s** (both tips settled within 4.3 mm of the plan's end); plan 21.9 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 93.3 mm, left 97.0 mm (to the task goal: right 93.4 / left 96.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 12.4 mm, left 4.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 21.9 s, both arms moving 5.8 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 37.0 | 20 |
| tip - tip (centres) | 45.0 | 28 |
| shaft - shaft (surface) | 37.0 | 20 |
| shaft - camera pole | 247.2 | 20 |
| shaft - camera | 144.8 | 20 |
| shaft - obstacle (pencil) | 40.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 311.6 | 284.7 |
| camera | 353.6 | 337.8 |
| plate | 47.5 | 79.1 |
| plate sponge | 105.7 | 97.6 |
| depth limit | 40.8 | 84.0 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 0.2 s, right: NOMINAL -> DEGRADED (residual, schedule (behind / off the plan))
  - t = 0.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 3.58 s, right: NOMINAL -> BACKUP_HOLD (feedback (feedback stale))
  - t = 3.52 s, left: NOMINAL -> BACKUP_HOLD (robot_status (mode 3 (power off), error flag))
- Monitor failures: 7:
  - right: residual: first at t = 0.2 s, 5 ticks
  - right: schedule: first at t = 0.2 s, 2 ticks
  - right: feedback: first at t = 3.58 s, 1047 ticks
  - right: progress: first at t = 23.52 s, 50 ticks
  - left: robot_status: first at t = 3.52 s, 1050 ticks
  - left: feedback: first at t = 3.58 s, 1047 ticks
  - left: progress: first at t = 23.52 s, 50 ticks
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 355; late control ticks: 0.
- Controller replies read: {'right': 176, 'left': 176}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
