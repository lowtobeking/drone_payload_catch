#!/usr/bin/env bash
# scripts/paper_sim/lib/gz_sitl.sh — Gazebo GUI/headless + Dual PX4-1.16 + MicroXRCEAgent helpers.

paper_sim_start_gz_and_px4() {
  local mode="$1"          # gui | headless
  local log_dir="$2"
  local b_sdf="$3"
  local b_pose_enu="$4"    # e.g. 0,5.0,0,0,0,0
  local b_model_name="${5:-x500_soft_net_1}"

  mkdir -p "$log_dir" "$HOME/px4_logs"
  rm -f "$log_dir"/*.log "$HOME/px4_logs"/px4_*.log 2>/dev/null || true

  echo "### [1/4] Starting Gazebo ($mode) with world: $SITL_WORLD"
  if [[ "$mode" == "gui" ]]; then
    # Separate server (-s -r) and low-priority GUI (-g) so rendering never starves control loops.
    gz sim -s -r "$SITL_WORLD" > "$log_dir/gz_server.log" 2>&1 &
    sleep 10
    nice -n 10 gz sim -g > "$log_dir/gz_gui.log" 2>&1 &
    sleep 8
  else
    gz sim -s -r "$SITL_WORLD" > "$log_dir/gz_server.log" 2>&1 &
    sleep 12
  fi

  echo "### [2/4] Starting MicroXRCEAgent + Dual PX4-1.16 SITL (A=x500_0, B=$b_model_name)"
  MicroXRCEAgent udp4 -p 8888 > "$log_dir/agent.log" 2>&1 &
  sleep 3

  # Isolated PX4 rootfs per instance: skip pwm_out_sim (prevents starving battery_simulator on wq:hp_default after arming)
  rm -rf "$log_dir/px4_rootfs/0" "$log_dir/px4_rootfs/1"
  mkdir -p "$log_dir/px4_rootfs/0" "$log_dir/px4_rootfs/1"
  cp -a "$PX4_DIR/build/px4_sitl_default/etc" "$log_dir/px4_rootfs/0/etc"
  cp -a "$PX4_DIR/build/px4_sitl_default/etc" "$log_dir/px4_rootfs/1/etc"
  python3 - "$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/rcS" \
    "$log_dir/px4_rootfs/0/etc/init.d-posix/rcS_paper" \
    "$log_dir/px4_rootfs/1/etc/init.d-posix/rcS_paper" <<'PY'
import sys
from pathlib import Path
src = Path(sys.argv[1]).read_text(encoding="utf-8")
marker = "uxrce_dds_client start"
assert marker in src, "rcS missing uxrce_dds_client start"
inject = "# --- Paper SITL pure sim-time (prevents timesync jump dropping battery_status) ---\nparam set UXRCE_DDS_SYNCT 0\n"
out = src.replace(marker, inject + marker, 1)
out = out.replace("if ! pwm_out_sim start -m sim", "if false # pwm_out_sim skipped for gz_bridge")
out = out.replace("tone_alarm start", "# tone_alarm start (disabled in SITL)")
for dst in sys.argv[2:]:
    Path(dst).write_text(out, encoding="utf-8")
PY

  (
    cd "$log_dir/px4_rootfs/0" || exit 1
    PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500 \
      PX4_GZ_MODEL_POSE="0,0,0,0,0,0" \
      "$PX4_DIR/build/px4_sitl_default/bin/px4" -d -i 0 \
      -w "$log_dir/px4_rootfs/0" -s "etc/init.d-posix/rcS_paper" \
      "$log_dir/px4_rootfs/0" \
      < /dev/null > "$HOME/px4_logs/px4_0.log" 2>&1 &
  )
  sleep 10

  local bpx bpy bpz _rest
  IFS=',' read -r bpx bpy bpz _rest <<< "$b_pose_enu"
  gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 \
    --req "sdf_filename: \"$b_sdf\", name: \"$b_model_name\", allow_renaming: false, pose: { position: { x: ${bpx:-0}, y: ${bpy:-5.0}, z: ${bpz:-0} } }" \
    >/dev/null 2>&1
  sleep 2

  (
    cd "$log_dir/px4_rootfs/1" || exit 1
    PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500 PX4_GZ_MODEL_NAME="$b_model_name" \
      "$PX4_DIR/build/px4_sitl_default/bin/px4" -d -i 1 \
      -w "$log_dir/px4_rootfs/1" -s "etc/init.d-posix/rcS_paper" \
      "$log_dir/px4_rootfs/1" \
      < /dev/null > "$HOME/px4_logs/px4_1.log" 2>&1 &
  )

  echo "### [3/4] Waiting for Dual PX4 Ready..."
  for k in $(seq 1 40); do
    sleep 3
    local r0 r1
    r0=$(grep -ac "Ready for takeoff" "$HOME/px4_logs/px4_0.log" 2>/dev/null || true)
    r1=$(grep -ac "Ready for takeoff" "$HOME/px4_logs/px4_1.log" 2>/dev/null || true)
    r0="${r0:-0}"; r1="${r1:-0}"
    if [[ "${r0:-0}" -ge 1 && "${r1:-0}" -ge 1 ]]; then
      echo "  Dual PX4 READY (~$((k*3))s)"
      sleep 6
      return 0
    fi
  done
  echo "  WARNING: PX4 Ready timeout; continuing with diagnostics." >&2
  return 0
}
