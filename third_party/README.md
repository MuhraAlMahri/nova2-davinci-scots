# Third-party files

These files are not ours. They are included so that the repository runs as cloned (decision of the group for the
course submission, 2026-12-11). Neither upstream carries a licence: all rights stay with their authors, and the files
must not be redistributed beyond this submission without asking them.

| folder | what | source | author |
|---|---|---|---|
| `nova2_description/` | Nova 2 URDF and STL meshes, used to draw the arms in the viewer and the videos | `Dobot-Arm/DOBOT_6Axis_ROS2_V3`, `dobot_rviz`, commit `34a9fce` | Dobot |
| `nova2_slave_control/` | fake Nova 2 controllers (`fake_robot.py`) and the kinematics they need: the rehearsal target that speaks the Nova 2 TCP protocol | `giakhuyendihoc/nova2-dual-arm-teleop`, branch `in_progress`, commit `29c34bb`, `ros2_ws/src/nova2_slave_control/nova2_slave_control` | Gia Khuyen (fork of Omar Abdelshafi Mohamed's `nova2-dual-arm-teleop`) |

`scripts/setup_assets.sh` re-fetches both folders from their sources (the fork is private and needs access).
