#!/usr/bin/env bash
# scripts/paper_sim/tools/run_journal_campaign.sh — Batch PX4-1.16 + Gazebo SITL journal campaign.
#
# Runs 7 representative paper experiments in headless Gazebo SITL, saving 20 Hz trajectory CSVs
# and summary JSONs under logs/paper_sim/journal_campaign/.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
CAMPAIGN_DIR="${CAMPAIGN_DIR:-$PROJECT_ROOT/logs/paper_sim/journal_campaign}"
mkdir -p "$CAMPAIGN_DIR"

run_case() {
  local name="$1"
  local scene="$2"
  local method="$3"
  local mass_g="$4"
  local delay_s="$5"
  local loss="$6"
  local keep_s="${7:-95}"
  local out_dir="$CAMPAIGN_DIR/$name"

  echo ""
  echo "======================================================================"
  echo " [Campaign] Case: $name (SCENE=$scene METHOD=$method MASS=${mass_g}g d=${delay_s}s loss=$loss)"
  echo "======================================================================"

  for attempt in 1 2 3; do
    set +e
    SCENE="$scene" METHOD="$method" MASS_G="$mass_g" DELAY_S="$delay_s" LOSS="$loss" \
      KEEP_S="$keep_s" LOG_DIR="$out_dir" \
      bash "$SCRIPT_DIR/run_paper_gui.sh" headless
    rc=$?
    set -e
    if [[ "$rc" -eq 0 ]]; then
      echo "  [Campaign] $name COMPLETED (attempt $attempt)"
      return 0
    elif [[ "$rc" -eq 42 ]]; then
      echo "  [Campaign] $name hit transient DDS startup glitch (rc=42); retrying (attempt $((attempt+1))/3)..."
      sleep 4
    else
      echo "  [Campaign] $name exited with rc=$rc (attempt $attempt); retrying once..."
      sleep 4
    fi
  done
  echo "  [Campaign] WARNING: $name did not return rc=0 after 3 attempts." >&2
  return 0
}

# 1. Nominal Full_Proposed (300g, d=0.20s)
run_case "01_full_300g_d020"       1 full          300 0.20 0.00 95
# 2. Blind variable mass: 100g + 15% packet loss
run_case "02_full_100g_loss15"     3 full          100 0.20 0.15 95
# 3. Blind variable mass: 500g + 15% packet loss
run_case "03_full_500g_loss15"     3 full          500 0.20 0.15 95
# 4. Ablation 1: StateOnly (no intent sharing)
run_case "04_abl_state_only_300g"  2 state_only    300 0.20 0.00 95
# 5. Ablation 3: AbsSigma (absolute EKF sigma misuse -> safe abort)
run_case "05_abl_abs_sigma_300g"   2 abs_sigma     300 0.20 0.00 90
# 6. External Baseline 2: Undelayed Spherical CBF
run_case "06_ext_spherical_cbf"    2 spherical_cbf 300 0.20 0.00 95
# 7. Scene 4: Fault-injection ABORT & timeout failsafe
run_case "07_scene4_abort_failsafe" 4 full         200 0.25 0.30 85

echo ""
echo "=== Campaign Finished. Summaries: ==="
python3 - "$CAMPAIGN_DIR" <<'PY'
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
rows = []
for p in sorted(root.glob("*/summary.json")):
    d = json.loads(p.read_text(encoding="utf-8"))
    d["case"] = p.parent.name
    rows.append(d)
    print(
        f"{d['case']:28s} | rel={str(d.get('released')):5s} catch={str(d.get('caught')):5s} "
        f"abort={str(d.get('aborted')):5s} | h_min={d.get('h_cbf_min')} | "
        f"zB_min={d.get('z_b_min_post_release_m')} | xy_err={d.get('catch_xy_err_m')}"
    )
(root / "campaign_summary.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
PY
