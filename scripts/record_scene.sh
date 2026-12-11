#!/usr/bin/env bash
# Record where the sponge and the force-sensor (load-cell) plate stand now, by touching their corners with the knife tip.
# READ ONLY: this never moves the arms. You move the tip by hand (nova2: select the RIGHT arm, Enable, Drag on).
#   Part 1: the 4 corners of the sponge top            -> results/touch_check/<time>/sponge_fit.json
#   Part 2: the 4 corners of the force-sensor plate top, its tallest part and the slider block's faces
#                                                       -> results/touch_check/<time>/platform_fit.json
# At each point: put the tip ON the surface about 3 mm in from both edges, just touching, then press Enter.
# Type s + Enter to skip a point the tip cannot reach (the plate's back corners, the slider faces).
# Setup: both arms powered and on the network; the right gripper node running (it reads the wrist back).
# Usage:  bash scripts/record_scene.sh            # sponge, then plate
#         bash scripts/record_scene.sh sponge     # only the sponge       (or: plate)
#         bash scripts/record_scene.sh pole [left]   # the camera pole and the camera (with the knife, or the gripper)
set -u
cd "$(dirname "$0")/.."
what="${1:-both}"
if [ "$what" = "both" ] || [ "$what" = "sponge" ]; then
  echo "=================== 1/2 SPONGE: its 4 top corners (knife tip) ==================="
  .venv/bin/python scripts/touch_check.py --corners --arm right || { echo "STOPPED at the sponge corners."; exit 1; }
fi
if [ "$what" = "both" ] || [ "$what" = "plate" ]; then
  echo
  echo "=================== 2/2 FORCE-SENSOR PLATE: its top corners, tallest part, slider faces ==================="
  .venv/bin/python scripts/touch_check.py --platform --arm right || { echo "STOPPED at the plate."; exit 1; }
fi
if [ "$what" = "pole" ]; then
  echo "=================== CAMERA POLE and CAMERA: pole faces at two heights, camera lowest / front / ends ==================="
  .venv/bin/python scripts/touch_check.py --pole --arm "${2:-right}" || { echo "STOPPED at the camera pole."; exit 1; }
fi
echo
echo "Done. The two newest folders in results/touch_check/ hold the measurements:"
ls -dt results/touch_check/* | head -2
