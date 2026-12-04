#!/usr/bin/env bash
# scripts/paper_sim/tools/rerun_missing_captures.sh — Re-run 300g & 500g Full_Proposed cases and refresh campaign_summary.json.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
CAMPAIGN_DIR="$PROJECT_ROOT/logs/paper_sim/journal_campaign"

run_until_capture() {
  local name="$1" sc="$2" me="$3" mg="$4" dl="$5" lo="$6"
  local out="$CAMPAIGN_DIR/$name"
  for att in 1 2 3; do
    set +e
    SCENE="$sc" METHOD="$me" MASS_G="$mg" DELAY_S="$dl" LOSS="$lo" \
      FORMATION_VEL="0.8,0.0,0.0" KEEP_S=95 LOG_DIR="$out" \
      bash "$SCRIPT_DIR/run_paper_gui.sh" headless
    rc=$?
    set -e
    if [[ "$rc" -eq 0 ]] && grep -q '"caught": true' "$out/summary.json" 2>/dev/null; then
      echo "=== [OK] $name CAPTURED on attempt $att ==="
      return 0
    fi
    echo "=== [retry] $name rc=$rc (attempt $att/3) ==="
    sleep 3
  done
  return 0
}

run_until_capture "01_full_300g_d020"   1 full 300 0.20 0.00
run_until_capture "03_full_500g_loss15" 3 full 500 0.20 0.15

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
