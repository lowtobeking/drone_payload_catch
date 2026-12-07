#!/usr/bin/env bash
# tools/run_paper_flight.sh — One-command paper experiment launcher & ros2 bag recorder
#
# Default mode is --dry-run (safe preview). Pass --execute to actually launch on Jetson.
# Never bypasses release_guard, fleet_config, or safety_supervisor.
#
# Examples:
#   bash tools/run_paper_flight.sh --list
#   bash tools/run_paper_flight.sh --preset s6_b_solo_catch --role b --dry-run
#   bash tools/run_paper_flight.sh --preset s8_full_proposed --role a --bag --execute
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PRESET=""
ROLE=""
AERO_CALIB=""
FLEET_CONFIG=""
RELEASE_ID=""
DELAY=""
DROP=""
MASS_PRIOR=""
RECORD_BAG=0
EXECUTE=0
BAG_DIR="$ROOT/logs/bags"

usage() {
  cat <<'EOF'
Usage: run_paper_flight.sh [options]
  --list                   List all S6-S9 experiment presets
  --preset <name>          Preset name (e.g. s6_b_solo_catch, s8_full_proposed)
  --role <a|b>             Aircraft role
  --aero-calib <path>      Optional downwash calibration JSON/YAML
  --fleet-config <path>    Fleet config YAML (required by catch_real_launch.py for role a/b)
  --release-id <sha256>    Verified 64-hex release_id
  --delay <sec>            Override injected comm delay (s)
  --drop <prob>            Override injected packet drop prob [0,1)
  --mass-prior <kg>        Override mass prior (kg)
  --bag                    Record ROS2 bag into logs/bags/<timestamp>_<preset>_<role>
  --bag-dir <dir>          Custom bag output directory
  --dry-run                Print resolved commands without executing (default)
  --execute                Actually run ros2 launch (and optional ros2 bag record)
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --list)
      python3 "$ROOT/tools/paper_flight_presets.py" --list
      exit 0
      ;;
    --preset) PRESET="$2"; shift 2 ;;
    --role) ROLE="$2"; shift 2 ;;
    --aero-calib) AERO_CALIB="$2"; shift 2 ;;
    --fleet-config) FLEET_CONFIG="$2"; shift 2 ;;
    --release-id) RELEASE_ID="$2"; shift 2 ;;
    --delay) DELAY="$2"; shift 2 ;;
    --drop) DROP="$2"; shift 2 ;;
    --mass-prior) MASS_PRIOR="$2"; shift 2 ;;
    --bag) RECORD_BAG=1; shift ;;
    --bag-dir) BAG_DIR="$2"; shift 2 ;;
    --dry-run) EXECUTE=0; shift ;;
    --execute) EXECUTE=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage; exit 2 ;;
  esac
done

if [[ -z "$PRESET" || -z "$ROLE" ]]; then
  echo "Error: --preset and --role are required." >&2
  usage
  exit 2
fi

PY_ARGS=(--preset "$PRESET" --role "$ROLE")
[[ -n "$AERO_CALIB" ]] && PY_ARGS+=(--aero-calib "$AERO_CALIB")
[[ -n "$FLEET_CONFIG" ]] && PY_ARGS+=(--fleet-config "$FLEET_CONFIG")
[[ -n "$RELEASE_ID" ]] && PY_ARGS+=(--release-id "$RELEASE_ID")
[[ -n "$DELAY" ]] && PY_ARGS+=(--delay "$DELAY")
[[ -n "$DROP" ]] && PY_ARGS+=(--drop "$DROP")
[[ -n "$MASS_PRIOR" ]] && PY_ARGS+=(--mass-prior "$MASS_PRIOR")

LAUNCH_CMD="$(python3 "$ROOT/tools/paper_flight_presets.py" "${PY_ARGS[@]}" --format shell)"
BAG_TOPICS="$(python3 "$ROOT/tools/paper_flight_presets.py" "${PY_ARGS[@]}" --format bag-topics)"
STAMP="$(date +%Y%m%d_%H%M%S)"
BAG_OUT="$BAG_DIR/${STAMP}_${PRESET}_${ROLE}"

echo "============================================================"
echo "Paper Flight Preset : $PRESET (role=$ROLE)"
echo "Mode                : $([[ $EXECUTE -eq 1 ]] && echo 'EXECUTE' || echo 'DRY-RUN')"
echo "Launch Command      : $LAUNCH_CMD"
if [[ $RECORD_BAG -eq 1 ]]; then
  echo "Bag Output          : $BAG_OUT"
  echo "Bag Command         : ros2 bag record -o $BAG_OUT $BAG_TOPICS"
fi
echo "============================================================"

if [[ $EXECUTE -eq 0 ]]; then
  echo "[DRY-RUN] Pass --execute on the target Jetson after preflight check to launch."
  exit 0
fi

BAG_PID=""
cleanup() {
  if [[ -n "$BAG_PID" ]] && kill -0 "$BAG_PID" 2>/dev/null; then
    echo "Stopping ros2 bag recorder (pid=$BAG_PID)..."
    kill -INT "$BAG_PID" 2>/dev/null || true
    wait "$BAG_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if [[ $RECORD_BAG -eq 1 ]]; then
  mkdir -p "$BAG_DIR"
  # shellcheck disable=SC2086
  ros2 bag record -o "$BAG_OUT" $BAG_TOPICS &
  BAG_PID=$!
  sleep 1
fi

eval "$LAUNCH_CMD"
