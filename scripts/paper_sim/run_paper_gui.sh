#!/usr/bin/env bash
# scripts/paper_sim/run_paper_gui.sh — Unified Paper Gazebo GUI + RViz2 Simulation Launcher.
#
# Usage:
#   bash scripts/paper_sim/run_paper_gui.sh [gui|headless]
#
# Key environment overrides:
#   SCENE=1|2|3|4           Paper scenario preset (default: 1)
#   METHOD=full|state_only|no_debias|abs_sigma|pure_mpc|spherical_cbf|fixed_pid
#   MASS_G=100|200|300|500  Visually identical cylindrical payload mass (g)
#   DELAY_S=0.20            Simulated inter-UAV telemetry latency (s)
#   LOSS=0.0                Simulated packet loss rate [0.0..0.30]
#   LAUNCH_RVIZ=1           Also launch RViz2 paper theory overlay window (default: 1 in gui mode)
#   KEEP_S=120              Max mission observation duration (s)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
MODE="${1:-gui}"
if [[ "$MODE" != "gui" && "$MODE" != "headless" ]]; then
  echo "Usage: bash $0 [gui|headless]" >&2
  exit 2
fi

SCENE="${SCENE:-1}"
case "$SCENE" in
  1) PRESET="$SCRIPT_DIR/presets/scene1_nominal.env" ;;
  2) PRESET="$SCRIPT_DIR/presets/scene2_ablation.env" ;;
  3) PRESET="$SCRIPT_DIR/presets/scene3_blind_mass.env" ;;
  4) PRESET="$SCRIPT_DIR/presets/scene4_abort_failsafe.env" ;;
  *) echo "[error] Invalid SCENE='$SCENE' (expected 1..4)" >&2; exit 2 ;;
esac

# shellcheck source=presets/scene1_nominal.env
source "$PRESET"
# shellcheck source=lib/common.sh
source "$SCRIPT_DIR/lib/common.sh"
# shellcheck source=lib/gz_sitl.sh
source "$SCRIPT_DIR/lib/gz_sitl.sh"
# shellcheck source=lib/method_profiles.sh
source "$SCRIPT_DIR/lib/method_profiles.sh"

paper_sim_init_env "$PROJECT_ROOT"
paper_sim_method_args "$METHOD"

# Ensure generated paper models exist
B_SDF="$PROJECT_ROOT/models/paper_models/x500_soft_net/model.sdf"
PAYLOAD_SDF="$PROJECT_ROOT/models/paper_models/payload_cyl_${MASS_G}g_attached/model.sdf"
if [[ ! -f "$B_SDF" || ! -f "$PAYLOAD_SDF" ]]; then
  python3 "$SCRIPT_DIR/tools/gen_paper_models.py"
fi

B_OFFSET="${B_OFFSET:-5.0,0.0,0.0}"
B_POSE_ENU="${B_POSE_ENU:-0,5.0,0,0,0,0}"
RELEASE_Z="${RELEASE_Z:-0.42}"
LAUNCH_RVIZ="${LAUNCH_RVIZ:-$( [[ "$MODE" == "gui" ]] && echo true || echo false )}"
if [[ "$LAUNCH_RVIZ" == "1" ]]; then LAUNCH_RVIZ="true"; fi
if [[ "$LAUNCH_RVIZ" == "0" ]]; then LAUNCH_RVIZ="false"; fi

LOG_DIR="${LOG_DIR:-$PROJECT_ROOT/logs/paper_sim/${SCENE_LABEL}_${METHOD_LABEL}_m${MASS_G}g}"
mkdir -p "$LOG_DIR"

trap paper_sim_cleanup EXIT
paper_sim_cleanup
sleep 2

echo "======================================================================"
echo " Paper Gazebo GUI Simulation | $SCENE_LABEL | $METHOD_LABEL ($MODE)"
echo " Mass=${MASS_G}g | Delay=${DELAY_S}s | Loss=${LOSS} | Vel=[$FORMATION_VEL]"
echo " World: $SITL_WORLD"
echo " Logs : $LOG_DIR"
echo "======================================================================"

paper_sim_start_gz_and_px4 "$MODE" "$LOG_DIR" "$B_SDF" "$B_POSE_ENU" "x500_soft_net_1"

echo "### [3.5/4] Running mandatory dual-UAV preflight check..."
PF_REPORT="$LOG_DIR/preflight.json"
if ! python3 "$PROJECT_ROOT/tools/preflight_check.py" --live --logs \
    --param-profile sitl --param-mavlink-a udpout:127.0.0.1:18570 \
    --param-mavlink-b udpout:127.0.0.1:18571 --write-approval "$PF_REPORT" \
    > "$LOG_DIR/preflight.log" 2>&1; then
  echo "  [error] Preflight check failed; see $LOG_DIR/preflight.log" >&2
  tail -n 20 "$LOG_DIR/preflight.log" >&2 || true
  exit 1
fi
echo "  Preflight APPROVED -> $PF_REPORT"

echo "### [4/4] Launching ROS 2 Paper Stack (C1-C5 + RViz2=$LAUNCH_RVIZ)"
REC_PID=""
if [[ "${RECORD_METRICS:-1}" == "1" ]]; then
  python3 "$SCRIPT_DIR/tools/record_gazebo_run.py" \
    --out-csv "$LOG_DIR/trajectory.csv" \
    --out-json "$LOG_DIR/summary.json" \
    --b-offset "$B_OFFSET" \
    --scene "$SCENE_LABEL" \
    --method "$METHOD_LABEL" \
    --mass-g "$MASS_G" \
    --delay-s "$DELAY_S" \
    --loss "$LOSS" \
    --cbf-shape "$CBF_SHAPE" > "$LOG_DIR/recorder.log" 2>&1 &
  REC_PID=$!
fi

# shellcheck disable=SC2086
timeout $((KEEP_S + 30)) ros2 launch payload_catch paper_sim_launch.py \
  preflight_report:="$PF_REPORT" \
  a_hover:="[$A_HOVER]" b_standby:="[$B_STANDBY]" b_offset:="[$B_OFFSET]" \
  release_offset:="[0.0, 0.0, $RELEASE_Z]" payload_release_offset:="$RELEASE_Z" \
  formation_vel:="[$FORMATION_VEL]" attach_to_a:=true \
  model_path:="$PAYLOAD_SDF" \
  funnel_mouth_radius:=0.25 funnel_eff_radius:=0.22 funnel_mount_height:=0.34 \
  funnel_depth:=0.14 funnel_restitution:=0.02 v_retain:=6.5 \
  align_xy_tol:=0.18 align_hold_s:=0.30 commit_hold_s:=0.15 formation_timeout_s:=20.0 \
  a_dive:="$A_DIVE" auto_min_dive:=false b_base_alt:=1.80 \
  rel_latency:="$DELAY_S" keepout_delay_s:="$DELAY_S" comm_delay_max_s:="$DELAY_S" \
  rel_dropout:="$LOSS" \
  enable_viz:=true launch_rviz:="$LAUNCH_RVIZ" \
  cbf_shape:="$CBF_SHAPE" true_mass_g:="$MASS_G" \
  method_label:="$METHOD_LABEL" scene_label:="$SCENE_LABEL" \
  viz_delay_s:="$DELAY_S" viz_b_offset:="[$B_OFFSET]" \
  $METHOD_EXTRA_ARGS > "$LOG_DIR/launch.log" 2>&1 &
LAUNCH_PID=$!

# Optional Scene 4 fault injection: publish /payload/release_abort after approach
if [[ "${FAULT_INJECT_ABORT:-0}" == "1" ]]; then
  (
    sleep 28
    echo "  [Scene4] Injecting /payload/release_abort fault..."
    ros2 topic pub --once /payload/release_abort std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1 || true
  ) &
fi

ELAPSED=0
DONE_HOLD=0
while [[ "$ELAPSED" -lt "$KEEP_S" ]]; do
  sleep 5
  ELAPSED=$((ELAPSED + 5))
  if (( ELAPSED % 15 == 0 )); then
    ev=$(grep -aoE 'CLIMB done|WAIT_A done|ALIGNED|FORMATION aligned|PAYLOAD RELEASED|STACK CAPTURED|ABORT|LAND' "$LOG_DIR/launch.log" 2>/dev/null | tail -1 || true)
    ph=$(grep -aoE 'B phase=[A-Z_]+' "$LOG_DIR/launch.log" 2>/dev/null | tail -1 || true)
    echo "  t+${ELAPSED}s | ${ph:-init} | ${ev:-running}"
  fi
  if [[ "$ELAPSED" -le 30 ]] && grep -aq "TASK PAUSED (latched): batt_stale" "$LOG_DIR/launch.log" 2>/dev/null; then
    echo "  [transient-sitl-glitch] Transient PX4 battery_status DDS glitch at startup; exiting with code 42."
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    kill -INT "${REC_PID:-0}" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
    wait "${REC_PID:-0}" 2>/dev/null || true
    exit 42
  fi
  if grep -aqE 'STACK CAPTURED|MISS|LAND：发出着陆指令' "$LOG_DIR/launch.log" 2>/dev/null; then
    DONE_HOLD=$((DONE_HOLD + 5))
    if [[ "$DONE_HOLD" -ge 10 ]]; then
      echo "  [early-stop] Mission terminal event observed; finalizing recording."
      break
    fi
  fi
done

kill -INT "$LAUNCH_PID" 2>/dev/null || true
sleep 2
kill -TERM "$LAUNCH_PID" 2>/dev/null || true
wait "$LAUNCH_PID" 2>/dev/null || true
if [[ -n "${REC_PID:-}" ]]; then
  kill -INT "$REC_PID" 2>/dev/null || true
  wait "$REC_PID" 2>/dev/null || true
fi
echo "### Summary (tail):"
grep -aE 'PAYLOAD RELEASED|STACK CAPTURED|ABORT|DIVE plan|LAND' "$LOG_DIR/launch.log" 2>/dev/null | tail -10 || true
echo "Done. Full logs: $LOG_DIR"
