#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/releases/c572836386251ca41f9588046358208d47b663fc9dd576afbdc7dd487b2076c1
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
exec python3 "$release/src/tools/a_solo_preflight.py" \
  --config /etc/payload_catch/a_action/flight.yaml \
  --action-config /etc/payload_catch/a_action/action.yaml \
  --host-profile /etc/payload_catch/a_action/host.yaml \
  --mavlink passive:eno1 \
  --out /home/nvidia/payload_catch_deploy/flight_logs/a_action_xy_hold_preflight_20261112.json
