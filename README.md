# nova2-davinci-scots

SCOTS-driven collaborative motion for two Dobot Nova 2 arms carrying da Vinci-style instruments
(right: knife, left: gripper): the two instrument tips move autonomously and together under controllers
synthesized with SCOTS / pFaces, with a supervisor and runtime monitors as the safety layer.

**Status:** Block 1 (instrument kinematics from the PDF) is built and tested. Nothing commands a robot:
dry run is the default, and the real-robot path (later blocks) refuses to run without `--hardware` and a
typed confirmation. Private repository; the upstream projects below are private and unlicensed.

## Sources and credits

| source | author | what we use | link |
|---|---|---|---|
| dual_franka_bridge_latest | Malak Mansour | the SCOTS/pFaces -> Franka pipeline: synthesize, plan offline, retime, validate, replay both arms on one clock | https://github.com/Malak-Mansour/dual_franka_bridge_latest |
| nova2-dual-arm-teleop | Omar Abdelshafi Mohamed | Nova 2 + instrument stack (robot I/O, instrument CAN drive, manual control) | https://github.com/omar8ahmed9/nova2-dual-arm-teleop |
| nova2-dual-arm-teleop (fork, branch `in_progress`) | giakhuyendihoc | kinematics/IK, ServoJ streaming, fake robot, calibration tools, `instrument_state.py` (measured instrument joints), force sensor, head interlock, pedal watchdog | https://github.com/giakhuyendihoc/nova2-dual-arm-teleop/tree/in_progress |
| Forward Kinematics of the Dual-Arm Surgical Instruments (PDF, Nov 2026) | Omar Abdelshafi Mohamed | flange-to-tip kinematics, `nova2scots/instrument.py` | `docs/instrument_kinematics.pdf` |
| pFaces / pFaces-SymControl (gb_fp kernel) | M. Khaled, M. Zamani | symbolic controller synthesis (MIT, kernel); pFaces binary under its own licence | https://github.com/mkhaled87/pFaces-SymControl |
| rob8501_safe_teleop | this group (ROB8501) | safety-filter, monitor, supervisor and planner modules, copied with provenance notes in later blocks | local |

License terms: the two davinci_instrument_control / console_vision packages upstream carry Apache-2.0 notices,
which are kept with any file taken from them; the other upstream code has no license (all rights reserved by
its authors). This repository stays private; ask the authors before sharing it or making it public.

## Layout

```
config/params.yaml        all parameters (units in comments, sources for measured values)
nova2scots/instrument.py  PDF flange -> tip transforms (eqs. 1, 8, 10, 13, 16, 32, 37)
scripts/                  one script per block (block1_kinematics.py: CAD vs measured tips, allowances)
tests/                    pytest
docs/                     the kinematics PDF and notes
```

## Block 1: instrument kinematics

```bash
python3 -m pytest -q                       # 11 tests from the PDF itself
python3 scripts/block1_kinematics.py       # CAD tips vs earlier measurements, wrist sensitivity, margins
```

- Right knife tip (wrist straight): (-607.1, 20.68, 31.85) mm in the flange frame; left gripper tip
  (590.1, -20.68, 31.85) mm. The tip used by planning and safety is always computed from the **measured**
  wrist angles (θ1 roll, θ2 pitch, θ3 yaw from `instrument_state.py`), never from a fixed TCP.
- The 2026-10-09 right calibration was a **gripper** tip: 5.2 mm from the CAD gripper tip, 19.9 mm
  (19.3 mm along the shaft) from the CAD knife tip. It is not used.
- The left CAD tip is 5.2 mm from the "box turned 180 deg about flange z" hypothesis: confirmed.

### Tip error allowance

| allowance | keep-out inflation | depth inflation | certified depth into the sponge (d_max 25 mm) | tip-to-tip threshold |
|---|---|---|---|---|
| 3 mm, TCP verified on the robot | 16 mm | 14 mm | 11 mm | 36 mm |
| **8 mm, CAD not verified (current)** | **21 mm** | **19 mm** | **6 mm** | **46 mm** |

8 mm = 1.5 x the 5 mm by which CAD and a real tip measurement differed, plus ~1 mm for 1-2 deg of wrist
read-back error (0.78 mm/deg on the knife, 0.37 mm/deg on the gripper). The wrist can move the knife tip up
to 42 mm (gripper 20 mm) over its limits, which is why the live angles are always used.
