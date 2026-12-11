#!/usr/bin/env bash
# Re-fetch the third-party files the simulation needs into third_party/ (they are committed since the course submission):
#   third_party/nova2_description/   Nova 2 URDF + STL meshes (Dobot DOBOT_6Axis_ROS2_V3, dobot_rviz)
#   third_party/nova2_slave_control/ fake Nova 2 controllers (nova2-dual-arm-teleop fork, branch in_progress)
# Neither upstream has a license, so they are copied locally for this group's use only.
#
#   bash scripts/setup_assets.sh
# Sources (first found wins; override with the variables):
#   DOBOT_ROS2_V3   local DOBOT_6Axis_ROS2_V3 checkout, else a sparse clone of the public GitHub repo
#   NOVA2_FORK      local clone of giakhuyendihoc/nova2-dual-arm-teleop, else a clone over git (needs access)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/third_party"
mkdir -p "$OUT"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

# ---------------------------------------------------------------- Nova 2 URDF + meshes
desc_src=""
for d in "${DOBOT_ROS2_V3:-}" "$HOME/DOBOT/nova2-dual-arm-teleop/references/DOBOT_6Axis_ROS2_V3" \
         "$HOME/nova2-dual-arm-teleop/references/DOBOT_6Axis_ROS2_V3"; do
  if [ -n "$d" ] && [ -f "$d/dobot_rviz/urdf/nova2_robot.urdf" ]; then desc_src="$d"; break; fi
done
if [ -z "$desc_src" ]; then
  echo "Nova 2 description: cloning https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V3 (sparse) ..."
  git clone -q --depth 1 --filter=blob:none --sparse https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V3 "$TMP/dobot"
  git -C "$TMP/dobot" sparse-checkout set dobot_rviz/urdf dobot_rviz/meshes/nova2
  desc_src="$TMP/dobot"
fi
mkdir -p "$OUT/nova2_description/meshes"
cp "$desc_src/dobot_rviz/urdf/nova2_robot.urdf" "$OUT/nova2_description/"
cp "$desc_src"/dobot_rviz/meshes/nova2/*.STL "$OUT/nova2_description/meshes/"
rev="$(git -C "$desc_src" rev-parse --short HEAD 2>/dev/null || echo unknown)"
printf 'Dobot-Arm/DOBOT_6Axis_ROS2_V3 dobot_rviz (nova2_robot.urdf, meshes/nova2), commit %s, from %s\nNo license (package.xml: "TODO: License declaration"). Included in the course submission (see third_party/README.md); do not redistribute further.\n' \
  "$rev" "$desc_src" > "$OUT/nova2_description/SOURCE.txt"
echo "Nova 2 description: $(ls "$OUT/nova2_description/meshes" | wc -l) meshes from $desc_src ($rev)"

# ---------------------------------------------------------------- fake Nova 2 controllers
fork="${NOVA2_FORK:-$HOME/DOBOT/nova2-dual-arm-teleop-giakhuyen}"
PKG=ros2_ws/src/nova2_slave_control/nova2_slave_control
if [ ! -d "$fork/.git" ]; then
  echo "fake controllers: cloning giakhuyendihoc/nova2-dual-arm-teleop (branch in_progress; private, needs access) ..."
  fork="$TMP/fork"
  git clone -q --depth 1 --branch in_progress https://github.com/giakhuyendihoc/nova2-dual-arm-teleop "$fork"
fi
ref=origin/in_progress
git -C "$fork" rev-parse -q --verify "$ref" >/dev/null || ref=in_progress
mkdir -p "$TMP/pkg"
git -C "$fork" archive "$ref" "$PKG/fake_robot.py" "$PKG/kinematics.py" "$PKG/pose_math.py" "$PKG/robot_config.py" \
  | tar -x -C "$TMP/pkg"
rm -rf "$OUT/nova2_slave_control"
mkdir -p "$OUT/nova2_slave_control"
cp "$TMP/pkg/$PKG"/*.py "$OUT/nova2_slave_control/"
: > "$OUT/nova2_slave_control/__init__.py"
printf 'giakhuyendihoc/nova2-dual-arm-teleop %s (%s), %s: fake_robot.py, kinematics.py, pose_math.py, robot_config.py\nNo license. Included in the course submission (see third_party/README.md); do not redistribute further.\n' \
  "$ref" "$(git -C "$fork" rev-parse --short "$ref")" "$PKG" > "$OUT/nova2_slave_control/SOURCE.txt"
echo "fake controllers: $OUT/nova2_slave_control ($ref $(git -C "$fork" rev-parse --short "$ref"))"
