#!/usr/bin/env bash
# scripts/paper_sim/tools/verify_stack.sh — Validate scripts, SDF models, ROS 2 build & entry points.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
PKG_BASE="${PAYLOAD_CATCH_BASE:-$HOME/drone_package_20260908}"

sed -i 's/\r$//' \
  "$ROOT"/scripts/paper_sim/run_paper_gui.sh \
  "$ROOT"/scripts/paper_sim/lib/*.sh \
  "$ROOT"/scripts/paper_sim/presets/*.env \
  "$ROOT"/scripts/paper_sim/tools/verify_stack.sh
chmod +x \
  "$ROOT"/scripts/paper_sim/run_paper_gui.sh \
  "$ROOT"/scripts/paper_sim/lib/*.sh \
  "$ROOT"/scripts/paper_sim/tools/*.py \
  "$ROOT"/scripts/paper_sim/tools/*.sh

echo "=== [1/4] Bash syntax check ==="
for f in "$ROOT"/scripts/paper_sim/run_paper_gui.sh "$ROOT"/scripts/paper_sim/lib/*.sh "$ROOT"/scripts/paper_sim/presets/*.env; do
  bash -n "$f"
done
echo "  Bash syntax OK"

echo "=== [2/4] Python & SDF XML validation ==="
python3 -m py_compile \
  "$ROOT"/payload_catch/handoff_viz_node.py \
  "$ROOT"/launch/paper_sim_launch.py \
  "$ROOT"/scripts/paper_sim/tools/gen_paper_models.py

python3 - "$PKG_BASE" "$ROOT" <<'PY'
import sys, xml.etree.ElementTree as ET
pkg_base, root = sys.argv[1], sys.argv[2]
for p in [
    f"{pkg_base}/gz_overrides/worlds/handoff_arena.sdf",
    f"{root}/models/paper_models/x500_soft_net/model.sdf",
    f"{root}/models/paper_models/payload_cyl_100g_attached/model.sdf",
    f"{root}/models/paper_models/payload_cyl_300g_attached/model.sdf",
    f"{root}/models/paper_models/payload_cyl_500g_attached/model.sdf",
]:
    ET.parse(p)
print("  XML/SDF parse OK (5 files)")
PY

echo "=== [3/4] Rebuild payload_catch in ~/payload_catch_ws ==="
set +u
source "$ROOT/env.sh"
set -u
if [[ -d "$HOME/payload_catch_ws/src" ]]; then
  (cd "$HOME/payload_catch_ws" && colcon build --packages-select payload_catch --symlink-install 2>&1 | tail -n 15)
  set +u
  source "$HOME/payload_catch_ws/install/setup.bash"
  set -u
else
  echo "  NOTE: ~/payload_catch_ws/src not found; skipping colcon build."
fi

echo "=== [4/4] Verify ROS 2 executables & paper_sim_launch.py ==="
ros2 pkg executables payload_catch | grep -E "handoff_viz|a_node|b_node|payload_node"
ros2 launch payload_catch paper_sim_launch.py --show-args > /tmp/paper_sim_args.txt
head -n 16 /tmp/paper_sim_args.txt
rm -f /tmp/paper_sim_args.txt
echo "=== ALL CHECKS PASSED ==="
