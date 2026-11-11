# Lab runbook: from power-on to shutdown

Use this at the robots: two Nova 2 arms, the da Vinci instruments, and the lab PC (`roboticslab` account). It goes
from switching the controllers on to switching them off. Do the steps in order and tick them off.

> **Read this first: what moves the robots today.**
> - **This project's code never moves a robot.** `run_live.py` only reads the arms and wrists; the real-robot
>   path in `robot_io.py` refuses to start (see the README, "Safety rules").
> - **Every motion in this runbook goes through the teleop fork's `nova2` UI** (`~/nova2-dual-arm-teleop`):
>   Recover, Enable, Go to start, jogging, drag mode, its calibration tools. Their full guides are the fork's
>   `docs/operation.md` and `docs/calibration.md`.
> - **The SCOTS swap on the real arms is not available yet.** See [step 10](#10-moving-the-robots-with-scots-not-available-yet)
>   for what has to happen first.

---

## 0. People and roles

| role | who | job |
|---|---|---|
| **Operator** | at the PC | runs `nova2` and the terminals, says every motion out loud before confirming it |
| **Safety person** | standing at the arms | **one hand near the hardware e-stops** whenever an arm is enabled; watches the instrument tips, shafts and the rig |

- Never work alone with enabled arms.
- Each arm has its own hardware e-stop, and each cuts power to **only its own arm** (alarm 116).
- In `nova2`, **STOP** (`Ctrl+S`) stops the selected arm. **STOP ALL** (`Ctrl+E`) stops both and disables them
  (brakes on).

---

## 1. Before power-on (checklist)

- [ ] Workspace clear: no people, cables or tools in the arms' reach.
- [ ] Sponge rig in its measured place: frame 15 cm from the table edge and 17 cm from the front, sponge on the load
      cells, camera pole and camera fixed.
- [ ] Instruments mounted in their boxes, with the **knife on the right arm** and the gripper on the left; shafts not
      touching anything.
- [ ] Instrument CAN cable plugged into the PC (USB-CAN adapter); instrument boards still **off**.
- [ ] Both hardware e-stops released and within reach of the safety person.
- [ ] Nobody else on this PC is driving the arms (the robots are one user at a time).

---

## 2. Power-on

1. **Switch on both robot controllers** (the CCBOX of each arm) and **wait about a minute**.
2. **Switch on the instrument boards.**
3. On the PC, open a **fresh terminal** and check the robot network:
   ```bash
   ping -c 2 192.168.5.2      # right arm (knife)
   ping -c 2 192.168.5.1      # left arm (gripper)
   ```
   Both must answer. If they don't, check the robot network cable and that the PC's robot port has its static
   address `192.168.5.100/24`. The fork's `setup.sh --network <port>` created that profile.
4. Optional, for the camera view: `lsusb | grep -i realsense`. If nothing shows, replug the camera USB.

A fresh terminal already loads ROS 2 Humble, the fork's workspace and its DDS settings from `~/.bashrc`. Use fresh
terminals for every step below.

---

## 3. Arms up (in `nova2`)

```bash
nova2
```

1. Arm selector: **Both**.
2. If an arm shows power-off or an alarm: **Recover**. It retries for up to 3 minutes; after an e-stop the alarm can
   take that long to clear.
3. **Enable.** Both live panels should show mode **enabled** with no alarm banner.
4. Set the speed **low (10 %)** for everything in this runbook.

> **Safety person:** from now on the arms can move. Hand near the e-stops.

---

## 4. Instruments: calibrate (after every PC start or instrument power-off)

In `nova2`, Teleop panel, **one arm tab at a time**:

1. **Calibrate instrument** (right tab), then (left tab). This brings `can0` up and checks that both boards of that
   instrument answer. The wrist then moves through its range and ends **straight** (with the saved trim), jaws
   closed. If the tab shows **✗ instrument not connected**, check the board power and the CAN cable.
2. Look at each instrument from two sides: the wrist should continue the shaft line. If it is visibly bent, run the
   fork's trim tool for that arm (`ros2 run davinci_instrument_control instrument_trim --board left`) and redo 1.

The right instrument has the **knife glued into the jaws**. The fork always calibrates it with the jaws closed. Never
open the right jaws.

---

## 5. Go to the start pose (first arm motion)

1. Say "both arms to start" out loud; the safety person confirms they are ready.
2. Teleop panel → **Go to start** → confirm. Both arms move together to the teleop start pose (`new_start`): right
   `[-37, -13, -65, 51, 32, -35]`, left mirrored.
3. When asked a second time, confirm sending the instruments to their straight home.
4. Check by eye: both tips above the sponge, the shafts clear of each other, the camera and the rig.

This should be the pose the project's sanity checks were measured in (assumed so far): knife tip about 39 cm from
the table's knife-side front corner, gripper tip about 38 cm, instrument boxes about 56 cm apart. If a tape check
here gives clearly different numbers, write them down too.

---

## 6. Answer the open question (1 minute, no motion)

Stand at the **front of the table (operator side), facing the robots**, and write down:

- [ ] The **knife** is on my **left** / **right** (circle one).
- [ ] The frame is 15 cm from my **left** / **right** table edge.

The simulation model is currently the mirror image of the photos, and this answer decides the fix (README, "Known
issues", item 1). Send it back together with the results below.

---

## 7. Lab-day measurements (once; each makes the simulation and the safety margins match the real rig)

The fork's calibration tools **only read the robot pose**. The arm is moved by hand in drag mode.

**Before each measurement:**
1. Stop any teleop.
2. Hold the wrist straight in its own terminal, for the arm being measured:
   ```bash
   ros2 run davinci_instrument_control right_gripper_node --ros-args -p wrist_mode:=locked   # or left_gripper_node
   ```
3. In `nova2`, select that arm only → **Enable** → **Drag on**.
4. Keep the speed low and guide the arm slowly.

### 7a. Tip check (brings the tip allowance from 8 mm to 3 mm)

```bash
ros2 run nova2_slave_control tool_calibration --arm right     # then --arm left
```

Follow the wizard (fork `docs/calibration.md`, "Guided tool calibration"):
- **Tip:** pivot the closed tip in a dent or corner 6-10 times, tilting at least 30° in different directions.
- **Shaft:** two tape dots on opposite sides of the shaft; or use `--axis touch` without tape.
- **Check:** save, then do the live check.

| step | good | acceptable |
|---|---|---|
| tip fit RMS | ≤ 0.5 mm | ≤ 1.5 mm |
| live check: tip drift while rotating about it | < 2 mm | |

The left arm's design check reports false FAILs, because its box is turned 180°. Judge the left arm by its fit RMS.

**Send back:** `~/.ros/nova2_tcp/right_tcp.yaml` and `left_tcp.yaml` (and the printed RMS).

The comparison against this project's PDF tips is done afterwards, on the PC. Until it passes, the config stays at
`tcp_status: cad` with the 8 mm allowance.

### 7b. Base registration (replaces the estimated base positions)

1. Shaft end points on each arm (instrument boards may stay off: the shaft end is rigid):
   ```bash
   ros2 run nova2_slave_control tcp_calibration --arm right --name shaft_end
   ros2 run nova2_slave_control tcp_calibration --arm left --name shaft_end
   ```
2. Mark 5 points on the sponge table, at least 15 cm apart and not in a line. **Include the table's front corner on
   the knife side (the world origin O)** as point 1. Touch them in order with the right shaft end, then in the same
   order with the left:
   ```bash
   ros2 run nova2_slave_control base_registration --points 5
   ```
   It prints the left base relative to the right base: distance, height difference, yaw, tilt.
3. **Tape measurements** from the right base's centre:
   - [ ] along the table front edge to O;
   - [ ] perpendicular to the table front;
   - [ ] the height of the base mounting face relative to the table top.

**Send back:** the `base_registration` printout, `~/.ros/nova2_tcp/base_registration.yaml`, and the three tape numbers.
These fill `robots.right_base_xy`, `base_distance`, `left_base_yaw_deg` and `base_z` in `config/params.yaml`.

### 7c. Tape measurements (the remaining placeholders)

`cd ~/DOBOT/nova2-davinci-scots && .venv/bin/python scripts/show_tbd.py` lists them all. The ones to measure at the rig:

- [ ] camera underside height above the table top (now 28 cm, ±3 cm);
- [ ] instrument box length along the shaft, and its cross-section;
- [ ] frame plate rim width (plate around the open window);
- [ ] camera pole centre: distance from the table edge.

When done: **Drag off**, then stop the `*_gripper_node` terminals with `Ctrl+C`. They straighten the wrist on exit.

---

## 8. Instruments on for the live dry run

The live dry run reads the wrist angles that the fork's instrument nodes publish. Start one per arm, each in its own
terminal, holding the wrist straight:

```bash
ros2 run davinci_instrument_control right_gripper_node --ros-args -p wrist_mode:=locked    # terminal A
ros2 run davinci_instrument_control left_gripper_node --ros-args -p wrist_mode:=locked     # terminal B
```

Check that they publish (terminal C):

```bash
ros2 topic hz /instrument/right/joint_states        # about 10 Hz
ros2 topic echo --once /instrument/left/joint_states  # names roll, pitch, yaw, jaw; values near 0
```

These nodes command the instrument motors to hold the wrist straight; that is the fork's normal locked mode. They do
not move the arms.

---

## 9. The live dry run (this project; read only, nothing is sent)

Arms enabled and at the start pose (step 5); instrument nodes running (step 8); `nova2` may stay open. In a fresh
terminal:

```bash
cd ~/DOBOT/nova2-davinci-scots
.venv/bin/python scripts/run_live.py --robots lab --duration 60
```

**What it does:**
- reads both arms on the feedback port (30004) and asks the dashboard only `RobotMode()` / `GetErrorID()`;
- **never opens the motion port** (30003), so it cannot disturb `nova2`;
- reads the wrists from `/instrument/<arm>/joint_states`;
- runs the whole safety runtime on that live state;
- prints a status line every second.

**What you should see:**

| status line | meaning |
|---|---|
| `right: NOMINAL ... wrist [0.0, 0.0, 0.0] deg (xx ms)` for both arms | everything read and every monitor fine |
| `FAIL robot_status` | that arm is not enabled, or has an alarm: fix it in `nova2` |
| `FAIL wrist_age` | no or stale wrist read-back, or no calibration message: is that arm's `*_gripper_node` running (step 8)? Was this terminal opened fresh (same DDS settings)? |
| `FAIL wrist` | that wrist is more than 3° from straight while it should be straight: re-check the instrument (step 4) |
| `no valid feedback on port 30004` at start | network or IPs (step 2) |

**Optional checks during the run (no arm motion):**
- In `nova2`, **Disable** one arm for a few seconds: its line must switch to HOLD (`robot_status`), then return
  after **Enable**.
- Stop one `*_gripper_node` with `Ctrl+C`: within about 0.4 s that arm must switch to HOLD (`wrist_age`). Restart
  the node and it recovers.

**Results:** `results/live/<date-time>/`:
- `summary.md`: transitions, monitor failures, packets;
- `log.csv`: every tick;
- `would_send.txt`: the ServoJ commands it would have sent, all marked **NOT SENT**.

**Send back:** that folder.

`--nominal swap` (would-be commands of the swap plan) only runs when the arms are within 2° of the **swap's** start
joints. That is not the teleop start pose, so the run uses `hold` instead and says so. Do **not** move the arms to the
swap start by hand: those joints were checked in a model whose world frame and base positions are not confirmed yet
(steps 6 and 7b).

Stop the run with `Ctrl+C` (or let `--duration` end it).

---

## 10. Moving the robots with SCOTS (not available yet)

The real-robot path refuses to start, by design. Before the SCOTS swap can move the real arms, all of this has to
be done, in order:

1. **World frame:** step 6 answered, and the config (and the simulation) fixed accordingly.
2. **Registration:** step 7b in the config, and the simulation rerun so it matches the rig. The `show_scene.py`
   sanity checks must pass.
3. **Tips:** step 7a verified against the PDF tips (`tcp_status: verified`, 3 mm allowance). Then re-plan and rerun
   the simulation and the five fault scenarios; all must end safe.
4. **Live dry run** (step 9) clean on the lab arms, including the two optional checks.
5. **Hardware block:** a new build step that wires the real stream. It stays behind `--hardware`, the typed
   confirmation, both TCPs verified and the 10 mm/s cap, and is first tried at low speed, in the air, away from the
   rig. It does not exist yet and is built only on your go-ahead.

Until then, the arms move only through `nova2` (steps 3-5, 7).

---

## 11. Shutdown

1. `Ctrl+C` any running `run_live.py`.
2. `Ctrl+C` the instrument nodes (terminals A and B); wait for their safe-home message (wrist straight).
3. In `nova2`: **Go to start** (or **Home**: right first, then left).
4. **Disable** both arms. Close `nova2` and any camera view.
5. Switch off the instrument boards, then both robot controllers.

---

## 12. When something goes wrong

| situation | do this |
|---|---|
| anything unexpected while an arm moves | **hardware e-stop** (safety person) or **STOP ALL** (`Ctrl+E`) |
| e-stop was pressed (alarm 116, mode 3) | release the e-stop; in `nova2`: **Recover** (up to 3 min), **Enable** |
| alarm stays latched for minutes | each controller off for 10 s, back on, wait about a minute, **Recover** |
| alarm 17 (IK failure / near-singular target) | **Clear**; then jog in Joint mode away from the pose |
| `nova2` says another account's programs are running | that user must close their `nova2` / teleop first |
| `instrument not connected` | instrument boards powered? CAN cable plugged in? `ros2 run davinci_instrument_control instrument_check --up` |
| `run_live.py`: `no valid feedback` | `ping` both arms (step 2); are the arms powered and on the robot network? |
| `run_live.py`: `wrist_age` never clears | see the table in step 9; `ros2 topic list | grep instrument` must show both arms |
| `run_live.py`: `something is already listening on 127.0.0.2` | only with `--robots fake`: `pkill -f nova2_slave_control.fake_robot` |

---

## 13. What to send back after a lab session

- [ ] Step 6: which arm holds the knife, seen from the front.
- [ ] Step 7a: `right_tcp.yaml`, `left_tcp.yaml` and the printed RMS values.
- [ ] Step 7b: the `base_registration` printout and file, plus the three tape numbers.
- [ ] Step 7c: the tape measurements.
- [ ] Step 9: the `results/live/<date-time>/` folder.
- [ ] Anything that behaved differently from this runbook.
