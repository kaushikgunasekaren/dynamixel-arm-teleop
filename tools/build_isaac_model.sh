#!/usr/bin/env bash
# Rebuild the Isaac Sim / Isaac Lab model from robot_config.py + the CAD meshes:
#   robot_config.py + static/meshes + model/mass_props.json
#     -> model/arm.urdf          (tools/make_urdf.py)
#     -> model/usd/arm/arm.usda  (Isaac Lab's URDF converter, base fixed to the world)
# then run the simulation check (isaac/check_sim.py).
#
# Usage: tools/build_isaac_model.sh [--no-check]
# Needs Isaac Lab at ~/IsaacLab (override with ISAACLAB=/path).
set -euo pipefail
PROJECT="$(cd "$(dirname "$0")/.." && pwd)"
ISAACLAB="${ISAACLAB:-$HOME/IsaacLab}"

# 1. URDF from the project's own model (project venv)
"$PROJECT/.venv/bin/python" "$PROJECT/tools/make_urdf.py" "$PROJECT/model/arm.urdf"

# 2. URDF -> USD. Run Isaac Sim's bundled Python directly, from inside ~/IsaacLab:
#    `isaaclab.sh -p` would pick up a repo-local ~/IsaacLab/.venv (a separate uv environment)
#    and refuse to mix it with the downloaded Isaac Sim.
#    The importer never overwrites (a second run writes arm_1/), so start from an empty folder.
rm -rf "$PROJECT/model/usd"
cd "$ISAACLAB"
./_isaac_sim/python.sh scripts/tools/convert_urdf.py \
    "$PROJECT/model/arm.urdf" "$PROJECT/model/usd"
# No --fix_base: that adds a fixed joint to the WORLD ORIGIN, which yanks every cloned
# environment (offset by env_spacing) back to the origin on the first step and blows up the
# physics. isaac/arm_cfg.py pins the base with fix_root_link instead, which works anywhere.

# 3. Drive the simulated arm through test poses and compare with kinematics.py
if [ "${1:-}" != "--no-check" ]; then
    ./_isaac_sim/python.sh "$PROJECT/isaac/check_sim.py" 2>&1 | grep "\[check\]"
fi
