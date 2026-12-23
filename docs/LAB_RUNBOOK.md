# Lab runbook: from power-on to shutdown

Use this at the robots: two Nova 2 arms, the da Vinci instruments, and the lab PC (`roboticslab` account). It goes
from switching the controllers on to switching them off. Do the steps in order and tick them off.

> **Read this first: what moves the robots.**
> - Steps 1-9 move the arms only through the teleop fork's `nova2` UI (`~/nova2-dual-arm-teleop`): Recover, Enable,
>   Go to start, drag mode. The fork's full guides are its `docs/operation.md` and `docs/calibration.md`.
> - This project's measuring tools (`teach_points.py`, `check_tcp.py`, `run_live.py`) only **read** the robots.
> - **Step 11 is the SCOTS run on the real arms**, the same flow as the Franka setup: plan and check offline, then
>   stream to the robots.
>   - It refuses to start until steps 6-10 are done (tips verified, bases registered, a clean dry run).
>   - It refuses while any other program holds the arms or the instruments.
>   - It asks for a typed confirmation every time.
>   - The first real motion is always without the setup (`--first-run --no-sponge-setup`), then `--first-run` with the setup, then
>     the normal run.
> - **Two people for any arm motion** (step 0).
>
> **Which setup.** Steps 1 to 11b are the commissioning procedure. They were written for the first setup, a frame plate
> around the sponge, and the steps that name the frame (1, 6, 7b, 11.0) describe that setup. The frame has since been
> removed: the sponge now stands on the load-cell plate under the camera, and its place is measured by touch
> (`scripts/record_scene.sh`). The four tasks of the report are run as in step 11c.

---

## 0. People and roles

| role | who | job |
|---|---|---|
| **Operator** | at the PC | runs `nova2` and the terminals, says every motion out loud before confirming it |
| **Safety person** | standing at the arms | **one hand near the hardware e-stops** whenever an arm is enabled; watches the instrument tips, shafts and the setup |

- **Two people for ANY arm motion, no exceptions:** one at the PC (operator), one at the e-stops (safety person).
  This includes `nova2` Go to start, jogging, drag mode, the calibration tools, `--goto-start` and every SCOTS run. If
  the safety person has to leave, the operator stops the motion first (STOP ALL).
- Never work alone with enabled arms, even without motion.
- Each arm has its own hardware e-stop, and each cuts power to **only its own arm** (alarm 116).
- In `nova2`, **STOP** (`Ctrl+S`) stops the selected arm. **STOP ALL** (`Ctrl+E`) stops both and disables them
  (brakes on).

---

## 1. Before power-on (checklist)

- [ ] Workspace clear: no people, cables or tools in the arms' reach.
- [ ] Sponge setup in its measured place: frame 15 cm from the **gripper-side** (right) table edge and 17 cm from the
      front, sponge on the load cells, camera pole and camera fixed.
- [ ] Instruments mounted in their boxes, with the **knife on the right arm** (seen from the front: on the LEFT) and
      the gripper on the left arm (seen from the front: on the right); shafts not touching anything.
- [ ] Instrument CAN cable plugged into the PC (USB-CAN adapter); instrument boards still **off**.
- [ ] Both hardware e-stops released and within reach of the safety person.
- [ ] Nobody else is using the arms or the instruments: see [1a](#1a-nobody-else-on-the-arms-before-every-session-and-every-motion).

### 1a. Nobody else on the arms (before every session, and again before every motion)

The arms take **one** driving program at a time. If two programs drive the same arm, one is dropped mid-motion, or
both command the arm at once. The instruments likewise take one gripper node per arm.

1. **People:** ask in the team chat, or in person, that nobody uses the arms for the session. Teammates' code may
   run on other PCs on the robot network.
2. **This PC:**
   ```bash
   who                                                  # other users logged in? Check with them.
   ps -eo user,pid,args | grep -E "command_server|teleop_bridge|nova2_tui|nova2_shell|_gripper_node|console_publisher" | grep -v grep
   ss -tn state established | grep 192.168.5.          # :30003 = something is driving an arm
   ```
   The `ps` and `ss` lines must show **nothing**, except your own `*_gripper_node`s after step 8. If another user's
   programs show up, they stop them; never kill another user's processes yourself.
3. **Another user's teleop stack (e.g. Omar's).** A full teleop session of another user on this PC consists of:
   - both command servers (holding the motion ports);
   - both teleop bridges;
   - the console and pedal publishers;
   - both gripper nodes;
   - the force-sensor and microphone nodes;
   - the wrist cameras and the console viewer.

   **What to ask him to shut down** (send this before the session):

   > Hi Omar, I have the Nova 2 arms booked for <date, time>. Could you please, before then:
   > 1. In `nova2`: **Stop** teleop and wait for the instrument "safe-home" messages (the wrists straighten), then
   >    **Go to start**, **Disable** both arms, **Camera view → Close**, **Stop** the force-sensor and microphone
   >    panels, and quit `nova2`.
   > 2. If you started anything from a terminal (`ros2 launch master_console_bridge teleop.launch.py`,
   >    `command_server`, `teleop_bridge`, `*_gripper_node`, `console_viewer`, `force_sensor_node`, ...): **Ctrl+C**
   >    each one. Ctrl+C on the gripper nodes straightens the wrists; please don't kill them.
   > 3. Leave the instrument boards and the controllers powered.
   > 4. Tell me when it's done. Thanks!

   **How to check that his stack is fully stopped** (on this PC, any user):
   ```bash
   ps -eo user,pid,etime,args | grep -E "master_console_bridge|nova2_slave_control|davinci_instrument_control|console_vision|force_sensor|vocal_commentary|nova2_tui|teleop" | grep -v grep
   ss -tn state established | grep 192.168.5.          # must be empty: nothing connected to the arms
   ```
   Both must print **nothing**. If anything is left, ask him to stop it: the processes belong to him, and you cannot
   and must not stop them yourself. Also check `nova2` once: it shows a warning when another account's teleop is
   running. Run the check again right before step 11.
4. **Automatic check:** `run_sim.py --hardware` runs the same checks before it connects. It **refuses** if any program
   is connected to an arm's motion port, any teleop / driver / `nova2` shell process is running (any user), or another
   user's instrument nodes are running. Other logged-in users are reported. `run_live.py --robots lab` reports the
   same as notes.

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
4. Check by eye: both tips above the sponge, the shafts clear of each other, the camera and the setup.

This should be the pose the project's sanity checks were measured in (assumed so far): knife tip about 39 cm from
the table's knife-side front corner, gripper tip about 38 cm, instrument boxes about 56 cm apart. If a tape check
here gives clearly different numbers, write them down too.

---

## 6. Confirm the layout (1 minute, no motion)

Stand at the **front of the table (operator side), facing the robots**. The config assumes the following; tick
each that holds:

- [ ] The **knife** is on my **LEFT**, the gripper on my right.
- [ ] The frame is 15 cm from my **right** table edge (gripper side), 17 cm from the front.
- [ ] The camera pole stands to the **left** of the frame centre (knife side).

If any box is wrong, stop after step 7b and send the registration report: it will show where the setup really is.

---

## 7. Lab-day measurements (once; they make the model match the real setup)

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
- **Right arm: pivot the KNIFE tip.** The earlier calibration was taken on the jaw tip, about 20 mm away, so it fails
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
| `the frame fits but the camera pole does not ... OTHER side` | the mirrored layout: **stop and send me the report**, the setup config needs the fix |
| `base tilt > 2 deg` | touched heights are off (tip not on the plate surface), redo |

`--write` changes only the base poses and `registration.status` in `config/params.yaml`. Optional cross-check: the
fork's `base_registration` (`docs/calibration.md`).

### 7c. Tape measurements (the remaining placeholders)

`.venv/bin/python scripts/show_tbd.py` lists them. The ones to measure at the setup:

- [ ] camera unit size and pole height (camera underside 43 cm by ruler; the rest estimated from a photo);
- [ ] sponge layers: orange / yellow thickness (now 10 / 10 mm, a guess);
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

If the summary's **reach margin** shows a lift below +30 mm (or the plan fails because the registered bases are much
closer than estimated), find new targets, then repeat 7d:

```bash
.venv/bin/python scripts/propose_targets.py            # ranked candidates for the registered bases
.venv/bin/python scripts/propose_targets.py --tilt     # also tilted tool orientations (bases much closer)
.venv/bin/python scripts/propose_targets.py --write 1  # apply the best candidate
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
| `right: NOMINAL ... wrist [0.0, 0.0, 0.0] deg (xx ms)` for both arms | everything read and every backup filter fine |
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
- `summary.md`: transitions, backup-filter failures, packets;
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
.venv/bin/python scripts/run_sim.py --task swap --first-run --rehearse --goto-start --no-viewer   # as in 11a
.venv/bin/python scripts/run_sim.py --task swap --rehearse --goto-start --no-viewer               # as in 11b
```

**What to expect:**
- It lists what would still refuse on the real arms. That list must be **empty** after steps 7a-7b.
- It asks for the typed phrase.
- It moves the fake arms from the teleop start to the plan start along a model-checked path. If no path is clear, it
  refuses and lists why each candidate failed.
- It streams the swap. Results go to `results/rehearsal/`.

## 11. The SCOTS swap on the real arms: no-sponge-setup, first run, then the normal run

**Only when all of these hold:**
- [ ] 7a: both arms `PASS` and written;
- [ ] 7b: `OK` and written;
- [ ] 7d: simulation and all five fault scenarios safe;
- [ ] step 9: a clean live dry run;
- [ ] step 10: a rehearsal with an empty refusal list;
- [ ] 1a: nobody else on the arms or the instruments.

**Setup (for every run):**
1. Two people: operator at the PC, safety person at the e-stops.
2. Arms enabled at the teleop start pose (step 5), speed low.
3. Both instrument nodes in locked mode (step 8).
4. Sponge setup exactly as registered (removed for 11.0 only).
5. **Close `nova2`'s teleop.** The motion port takes one client per arm; the run refuses otherwise.
6. Step 1a's check is empty: nothing of another user is running.

### 11.0 Very first motion: no sponge setup, raised, half speed

The first real motion happens with nothing on the table that could be damaged.

1. **Mark the setup's position before removing it:** tape along the frame plate's outer front and side edges, and
   mark the camera pole's base plate. Registration (7b) was measured on the setup, so it must go back to exactly the
   same place.
2. **Remove the sponge setup:** frame plate, load cells, sponge. The camera pole and camera stay.
3. Preview, then the real arms:
   ```bash
   .venv/bin/python scripts/run_sim.py --task swap --first-run --no-sponge-setup --no-viewer                          # preview
   .venv/bin/python scripts/run_sim.py --task swap --first-run --no-sponge-setup --hardware --goto-start --no-viewer   # the real arms
   ```
   It asks you to type `SETUP REMOVED`, then the usual phrase.

**What `--no-sponge-setup` changes, for this run only:**
- **Still on:** every keep-out, so the arms keep clear of where the setup was, and every backup filter.
- **Labelled:** the summary says clearly that it was a no-sponge-setup run, and the results go to
  `results/hardware/swap_first_run_no_sponge_setup_<time>/`.

4. **Put the setup back** on the tape marks. **Check it's back in place:**
   ```bash
   .venv/bin/python scripts/teach_points.py --robots lab --arms right
   ```
   Touch the four frame corners and the pole as in 7b, **without `--write`**. In the report, "base xy / yaw" must
   agree with "config before" within **3 mm and 0.3°**. If it doesn't, move the setup until it does, or redo 7b with
   `--write` and step 7d.

Send the no-sponge-setup results before 11a.

### 11a. First run (cautious): the swap raised and at half speed

```bash
cd ~/DOBOT/nova2-davinci-scots
.venv/bin/python scripts/run_sim.py --task swap --first-run --no-viewer                          # preview, fake controllers
.venv/bin/python scripts/run_sim.py --task swap --first-run --hardware --goto-start --no-viewer   # the real arms
```

`--first-run` takes the same checked swap and raises it by up to **50 mm**, in the air above the setup. The raised plan
gets its own safety controllers and **the full plan check again**. If the full 50 mm fails a check (for example the
arm's reach limit), it steps down 10 mm at a time and **says which lift it uses**. With the swap targets chosen for
reach margin, the ruler-measured setup and the estimated bases, **+40 mm** passes (the full +50 mm fails its
re-check), so the first run uses +40 mm. After the registration (7b) the run
summary reports the lift again ("Reach margin"); if it drops below +30 mm, run `scripts/propose_targets.py`
(step 7d). The tip speed is capped at **5 mm/s** (half), so the swap takes about 1.5 minutes.

Watch for:
- the tips following the preview video;
- no instrument or shaft coming near the camera, the pole or the other arm;
- the arms holding still at the end.

Results: `results/hardware/swap_first_run_<time>/`. **Send them before the normal run.** Go back to the teleop start
pose with `nova2` → Go to start.

### 11b. Normal run (only after 11a went as expected)

```bash
.venv/bin/python scripts/run_sim.py --task swap --hardware --goto-start --no-viewer
```

**What happens (both runs):**
1. **Checks:** nobody else on the arms (1a), every gate (tips, registration, arms enabled, wrist read-back). It
   refuses on any failure.
2. **Typed phrase:** `I AM AT THE E-STOP AND THE WORKSPACE IS CLEAR`.
3. **Move to the plan start:** a slow move (≤ 5°/s per joint, ≤ the tip-speed cap at the tips and shaft ends, one arm
   after the other), along a path checked against the setup and the other arm. It stops on any feedback, alarm or
   connection problem.
4. **The swap**, streamed at 50 Hz through the full safety runtime:
   - the SCOTS filter and every backup filter, including the live wrist read-back and the robot status;
   - the predictive two-arm gate;
   - the tip-speed cap (10 mm/s; 5 mm/s on the first run);
   - about 46 s (the first run about 1.5 min).
5. **Results** in `results/hardware/swap_<time>/`: video (when a display is available), clearance plot, summary,
   every command sent.

**Stopping:**
- **Hardware e-stop:** the safety person, any time.
- **`Ctrl+C`** in the terminal: streaming stops, and `ResetRobot()` stops the motion. The arms hold. This also
  works during the move to the start.
- **A backup-filter HOLD:** the arms stop and hold, then recover when the cause clears.

**After each run:** arms back with `nova2` → Go to start, then send the `results/hardware/...` folder.

### 11c. The four tasks (only after 11b went as expected)

```bash
bash scripts/record_scene.sh                    # read only: re-measure the sponge and the plate by touch
bash scripts/run_all_real.sh                    # T1 swap x4, T2 probe, T3 dissect, T4 supported cut
bash scripts/run_all_real.sh t5 t12             # only these (task names: swap probe t5 t12)
```

**What differs from 11b:**
- **Instrument nodes in `wrist_mode full`** (their default), not locked: every task turns the wrists to the pose it
  holds. Start `ros2 run davinci_instrument_control right_gripper_node` and `left_gripper_node`, one per terminal.
- **Start pose:** arms enabled in `nova2` with the tips at least 8 cm above the table, then `nova2` **closed**. Every
  task moves from the home pose to its start (`--goto-start`) and back home when it has finished (`--home-after`).
- **Speed:** up to 30 mm/s per axis, with a 40 mm/s cap on the tip speed.
- **Sponge:** the tasks are planned on the sponge position in `config/params.yaml`. `record_scene.sh` only records
  the touches (`results/touch_check/<time>/`). If they differ from the configuration, put the sponge back in its
  place or update the configuration; the tasks are then planned again.
- Each task asks for the typed phrase. `Ctrl+C` or a failure stops the sequence, and the remaining tasks are not run.

**Results:** `results/hardware/<task>_demo<legs>_<time>/` per run. `scripts/run_table.py <run folders>` prints their
table and `scripts/tracking_report.py swap probe t5 t12` plots the tracking of the latest run of each task.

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
| `run_live.py`: `wrist_age` never clears | see the table in step 9; `ros2 topic list \| grep instrument` must show both arms |
| `run_live.py`: `something is already listening on 127.0.0.2` | only with `--robots fake`: `pkill -f nova2_slave_control.fake_robot` |

---

## 14. What to send back after a lab session

- [ ] Step 6: which arm holds the knife, seen from the front.
- [ ] Step 7a: the `check_tcp.py` output (and `~/.ros/nova2_tcp/*_tcp.yaml`).
- [ ] Step 7b: `results/registration/<time>/` (report and samples).
- [ ] Step 7c: the tape measurements.
- [ ] Steps 7d / 10 / 11: the summaries, `results/live/...`, `results/hardware/...`.
- [ ] Anything that behaved differently from this runbook.
