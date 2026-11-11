# Lab runbook: from power-on to shutdown

Use this at the robots: two Nova 2 arms, the da Vinci instruments, and the lab PC (`roboticslab` account). It goes
from switching the controllers on to switching them off. Do the steps in order and tick them off.

> **Read this first: what moves the robots.**
> - Steps 1-9 move the arms only through the teleop fork's `nova2` UI (`~/nova2-dual-arm-teleop`): Recover, Enable,
>   Go to start, drag mode. The fork's full guides are its `docs/operation.md` and `docs/calibration.md`.
> - This project's measuring tools (`teach_points.py`, `check_tcp.py`, `run_live.py`) only **read** the robots.
> - **Step 11 is the SCOTS run on the real arms** (`run_sim.py --task swap --hardware`), the same flow as the Franka
>   setup: plan and check offline, then stream to the robots. It refuses to start until steps 6-10 are done (tips
>   verified, bases registered, a clean dry run), and it asks for a typed confirmation every time.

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

## 7. Lab-day measurements (once; they make the model match the real rig)

The tools in this step only **read** the robot pose. The arm is moved by hand in drag mode.

**Before each measurement:**
1. Stop any teleop.
2. Hold the wrists straight: start both instrument nodes in locked mode (step 8, terminals A and B), and leave them
   running.
3. In `nova2`, select the arm being measured → **Enable** → **Drag on**. Keep the speed low and guide the arm slowly.

### 7a. Tip check (brings the tip allowance from 8 mm to 3 mm)

```bash
ros2 run nova2_slave_control tool_calibration --arm right     # then --arm left
```

Follow the fork's wizard (`docs/calibration.md`, "Guided tool calibration"):
- **Right arm: pivot the KNIFE tip.** The October calibration was taken on the jaw tip, about 20 mm away, so it fails
  the check.
- **Left arm:** pivot the closed gripper jaws.
- Pivot 6-10 times in a dent or a corner, tilting at least 30° in different directions. Then save, and do the live
  check: the tip must drift less than 2 mm while rotating about it.

The left arm's design check reports false FAILs, because its box is turned 180°. Judge the left arm by its fit RMS.

Then compare the measured tips with this project's model:

```bash
cd ~/DOBOT/nova2-davinci-scots
.venv/bin/python scripts/check_tcp.py            # PASS / FAIL per arm, and why
.venv/bin/python scripts/check_tcp.py --write    # marks the arms that PASS: tcp_status: verified
```

An arm passes when its tip is within **3 mm** of the PDF tip and the fit RMS is **≤ 1.5 mm**. If an arm fails, redo
7a for it. If it keeps failing with the same distance, send the file: the model of that instrument needs correcting.

### 7b. Base registration (replaces the estimated base positions and settles the mirror question)

```bash
.venv/bin/python scripts/teach_points.py --robots lab
```

For **each arm** (right first), drag the tip onto each point it asks for and press Enter. It averages the tip for
0.25 s, so hold still. The points:

1. **Frame plate, top surface, front corner on the KNIFE-arm side.**
2. **Front corner on the GRIPPER-arm side.**
3. **Back corner on the GRIPPER-arm side.**
4. **Back corner on the KNIFE-arm side.**
5. **Camera pole:** the side facing the sponge, 15 cm above the table.

The corners are named by **arm**, not by your left and right, so they can't be mixed up. Keys: `s` skips a point,
`r` redoes the last one; at least 3 points per arm.

It then fits each base (position, yaw, tilt) and prints a verdict:

| verdict | do |
|---|---|
| `OK` for both arms | write it: `.venv/bin/python scripts/teach_points.py --samples results/registration/<time>/samples.json --write` |
| `<point>: residual ... re-touch it` | redo that arm (re-run, or `r` while touching) |
| `the frame fits but the camera pole does not ... OTHER side` | the mirrored layout: **stop and send me the report**, the rig config needs the fix |
| `base tilt > 2 deg` | touched heights are off (tip not on the plate surface), redo |

`--write` changes only the base poses and `registration.status` in `config/params.yaml`. Optional cross-check: the
fork's `base_registration` (`docs/calibration.md`).

### 7c. Tape measurements (the remaining placeholders)

`.venv/bin/python scripts/show_tbd.py` lists them. The ones to measure at the rig:

- [ ] camera underside height above the table top (now 28 cm, ±3 cm);
- [ ] instrument box length along the shaft, and its cross-section;
- [ ] frame plate rim width (plate around the open window).

Edit them in `config/params.yaml` (the comments say where).

When done: **Drag off** on both arms.

### 7d. Rebuild and re-check on the new numbers (on the PC, about 10 minutes, no robots involved)

```bash
.venv/bin/python scripts/show_scene.py                              # sanity checks; shafts must no longer touch
.venv/bin/python scripts/run_sim.py --task swap --no-viewer         # re-synthesizes, re-plans, checks, simulates
.venv/bin/python scripts/run_sim.py --task swap --inject all --no-viewer   # all five must end safe
```

**Stop here if:**
- the plan fails its checks;
- any fault scenario does not end safe;
- `show_scene.py` still shows touching shafts in the teleop start pose.

Send the outputs.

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

## 10. Rehearsal on the PC (no robots involved, about 1 minute)

The exact code path of the real run, against the fake controllers and a fake wrist, with the same prompts. Do it
once after step 7d, to see what the real run will print:

```bash
.venv/bin/python scripts/run_sim.py --task swap --rehearse --goto-start --no-viewer
```

**What to expect:**
- It lists what would still refuse on the real arms. That list must be **empty** after steps 7a-7b.
- It asks for the typed phrase.
- It moves the fake arms from the teleop start to the plan start along a model-checked path. If no path is clear, it
  refuses and lists why each candidate failed.
- It streams the swap. Results go to `results/rehearsal/`.

## 11. The SCOTS swap on the real arms

**Only when all of these hold:**
- [ ] 7a: both arms `PASS` and written;
- [ ] 7b: `OK` and written;
- [ ] 7d: simulation and all five fault scenarios safe;
- [ ] step 9: a clean live dry run;
- [ ] step 10: a rehearsal with an empty refusal list.

**Setup:**
1. Arms enabled at the teleop start pose (step 5), speed low.
2. Both instrument nodes in locked mode (step 8).
3. Sponge rig exactly as registered.
4. **Close `nova2`'s teleop.** The motion port takes one client per arm.
5. The safety person stands at the e-stops.

```bash
cd ~/DOBOT/nova2-davinci-scots
.venv/bin/python scripts/run_sim.py --task swap --hardware --goto-start --no-viewer
```

**What happens:**
1. It prints the gate checks (all must pass, or it refuses), the plan's clearances, and how to stop.
2. Type the phrase it shows: `I AM AT THE E-STOP AND THE WORKSPACE IS CLEAR`.
3. **Move to the plan start:** first a slow joint move (≤ 5°/s per joint, one arm after the other) along a path
   checked against the rig and the other arm. It stops on any feedback, alarm or connection problem.
4. **The swap**, streamed at 50 Hz through the full safety runtime:
   - the SCOTS filter and every monitor, including the live wrist read-back and the robot status;
   - the predictive two-arm gate;
   - a 10 mm/s per-axis tip cap;
   - about 30 s.
5. **Results** in `results/hardware/swap_<time>/`: video, clearance plot, summary, every command sent.

**Stopping:**
- **Hardware e-stop:** the safety person, any time.
- **`Ctrl+C`** in the terminal: streaming stops, and `ResetRobot()` stops the motion. The arms hold.
- **A monitor HOLD:** the arms stop and hold, then recover when the cause clears.

**After the run:**
- Arms back with `nova2` → Go to start.
- Send the `results/hardware/...` folder.
- On the first run, watch the tip paths against the video of the same plan in `results/sim/swap/video.mp4`.

## 12. Shutdown

1. `Ctrl+C` any running `run_live.py` / `run_sim.py --hardware` (the arms stop and hold).
2. `Ctrl+C` the instrument nodes (terminals A and B); wait for their safe-home message (wrist straight).
3. In `nova2`: **Go to start** (or **Home**: right first, then left).
4. **Disable** both arms. Close `nova2` and any camera view.
5. Switch off the instrument boards, then both robot controllers.

---

## 13. When something goes wrong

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

## 14. What to send back after a lab session

- [ ] Step 6: which arm holds the knife, seen from the front.
- [ ] Step 7a: the `check_tcp.py` output (and `~/.ros/nova2_tcp/*_tcp.yaml`).
- [ ] Step 7b: `results/registration/<time>/` (report and samples).
- [ ] Step 7c: the tape measurements.
- [ ] Steps 7d / 10 / 11: the summaries, `results/live/...`, `results/hardware/...`.
- [ ] Anything that behaved differently from this runbook.
