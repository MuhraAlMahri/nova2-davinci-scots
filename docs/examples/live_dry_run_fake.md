# Live I/O dry run (2026-11-10 20:47)

- Robots: fake (right 127.0.0.2, left 127.0.0.3); nominal command: hold; 18 s.
- NOTHING was sent to the robots or instruments by the live I/O: the motion port was never opened; its dashboard use is limited to the read-only queries RobotMode() and GetErrorID() (code allows only RobotMode(), GetErrorID(), GetAngle(), GetPose()). With --robots fake the TEST HARNESS (not the live I/O) sent EnableRobot() to the FAKE controllers.
- Late control ticks (skipped ahead, counted as missed deadlines): 0.
- Commands that WOULD have been streamed: 1434 (would_send.txt).

- right: 2189 feedback packets, 0 rejected; wrist messages 159, calibration received; dashboard {'mode': 5, 'error_id': '0,{[[],[],[],[],[],[],[]]},GetErrorID();', 't': 29537.45797516}
- left: 2188 feedback packets, 0 rejected; wrist messages 179, calibration received; dashboard {'mode': 5, 'error_id': '0,{[[],[],[],[],[],[],[]]},GetErrorID();', 't': 29537.458809758}

## Supervisor transitions

- t = 0.00 s, left: NOMINAL -> BACKUP_HOLD (robot_status (mode 4 (disabled), not enabled), wrist_age (no wrist read-back yet))
- t = 0.00 s, right: NOMINAL -> BACKUP_HOLD (robot_status (mode 4 (disabled), not enabled), wrist_age (no wrist read-back yet))
- t = 2.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
- t = 2.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
- t = 2.54 s, left: RECOVERY -> NOMINAL (new operator command)
- t = 2.54 s, right: RECOVERY -> NOMINAL (new operator command)
- t = 6.06 s, left: NOMINAL -> DEGRADED (wrist (wrist not straight))
- t = 9.10 s, left: DEGRADED -> NOMINAL (clear)
- t = 12.36 s, right: NOMINAL -> BACKUP_HOLD (wrist_age (wrist read-back stale))
- t = 14.62 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
- t = 14.64 s, right: RECOVERY -> NOMINAL (new operator command)

## Monitor failures

- right: robot_status: first at 0.00 s, 101 ticks
- right: wrist_age: first at 0.00 s, 90 ticks
- left: robot_status: first at 0.00 s, 101 ticks
- left: wrist_age: first at 0.00 s, 2 ticks
- left: wrist: first at 6.06 s, 152 ticks
