#!/usr/bin/env bash
# Fetch the reBot Arm B601-RS model (Seeed Studio, CERN-OHL-W-2.0) and build its convex-hull collision model.
#
#   ./tools/get_rebot.sh            -> code/out/rebot/ReBot_Arm_RS_hull.urdf  (chapter 27 finds it there)
#
# Only Rebot_Arm_description/RS is checked out (sparse, about 80 MB instead of the 640 MB repository).
set -eu
here="$(cd "$(dirname "$0")/.." && pwd)"
dst="$here/out/rebot"; src="$dst/reBot-DevArm"
mkdir -p "$dst"
if [ ! -d "$src/.git" ]; then
  git clone --depth 1 --filter=blob:none --sparse https://github.com/Seeed-Projects/reBot-DevArm.git "$src"
  git -C "$src" sparse-checkout set Rebot_Arm_description/RS
fi
echo "reBot-DevArm commit $(git -C "$src" rev-parse --short HEAD)"
py="${PLOT_PYTHON:-$HOME/.venv-roboplan/bin/python}"
"$py" -I "$here/tools/rebot_hulls.py" "$src/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf" "$dst"
