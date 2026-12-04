#!/usr/bin/env bash
# scripts/paper_sim/lib/common.sh — Shared environment, logging & cleanup helpers.

paper_sim_init_env() {
  local project_root="$1"
  local pkg_base="${PAYLOAD_CATCH_BASE:-$HOME/drone_package_20260908}"

  set +u
  source "$project_root/env.sh"
  set -u

  export SITL_WORLD="${PAPER_WORLD:-$pkg_base/gz_overrides/worlds/handoff_arena.sdf}"
  export DISPLAY="${DISPLAY:-:0}"
  # Prefer WSLg GPU hardware acceleration when /dev/dxg is present; fallback to software GL.
  if [[ -z "${LIBGL_ALWAYS_SOFTWARE:-}" && ! -e /dev/dxg ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1
  fi
  export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds:$project_root/models/paper_models:$project_root/models"
}

paper_sim_cleanup() {
  set +e
  for p in 'px4 -d -i' 'gz sim' MicroXRCEAgent 'paper_sim_launch|catch_stack_launch|a_node|b_node|payload_node|handoff_viz|rviz2'; do
    pkill -9 -f "$p" 2>/dev/null || true
  done
  rm -f /dev/shm/fastrtps_* 2>/dev/null || true
}
