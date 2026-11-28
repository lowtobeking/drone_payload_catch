#!/usr/bin/env bash
set -eo pipefail

if [[ $# != 3 ]]; then
  echo "usage: run_b_mocap_flight.sh CONFIG READER LOG_DIR" >&2
  exit 2
fi
cfg="$1"
reader="$2"
log_dir="$3"
bind_ip="${MOCAP_BIND_IP:-$(ip -4 -o addr show dev wlP1p1s0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -n1)}"
bind_ip="${bind_ip:-192.168.1.4}"
root="$(cd "$(dirname "$0")/.." && pwd)"
source "$root/deploy/runtime_env.sh"
source "$root/../ws/install/setup.bash"
mkdir -p -- "$log_dir/source"
export PYTHONPATH="$root:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1

/usr/bin/python3 -m payload_catch.mocap_source_node \
  --reader "$reader" --bind-ip "$bind_ip" --tracker planeB --sensor 1 \
  --topic /payload/mocap/b/raw_sample --seconds 0 --continuous-ground \
  --log-dir "$log_dir/source" > "$log_dir/source.log" 2>&1 &
source_pid=$!
/usr/bin/python3 -m payload_catch.mocap_odometry_node \
  --config "$cfg" --send-to-px4 --flight-receive-time --seconds 0 --continuous-flight \
  > "$log_dir/bridge.log" 2>&1 &
bridge_pid=$!
cleanup() {
  trap - EXIT INT TERM
  kill "$source_pid" "$bridge_pid" 2>/dev/null || true
  wait "$source_pid" "$bridge_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
if wait -n "$source_pid" "$bridge_pid"; then
  echo "B mocap source or bridge exited unexpectedly" >&2
else
  echo "B mocap source or bridge failed; see $log_dir" >&2
fi
exit 1
