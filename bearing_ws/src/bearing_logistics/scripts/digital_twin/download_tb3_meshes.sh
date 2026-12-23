#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../../../../.." && pwd)"
OUT="$ROOT/logs/dev/digital_twin/tb3_meshes"
mkdir -p "$OUT"
BASE="https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3/humble/turtlebot3_description/meshes"
curl -fsSL "$BASE/bases/waffle_pi_base.stl" -o "$OUT/waffle_pi_base.stl"
curl -fsSL "$BASE/wheels/left_tire.stl"     -o "$OUT/left_tire.stl"
curl -fsSL "$BASE/wheels/right_tire.stl"    -o "$OUT/right_tire.stl"
curl -fsSL "$BASE/sensors/lds.stl"          -o "$OUT/lds.stl"
echo "Downloaded official ROBOTIS Waffle Pi STLs to $OUT"
