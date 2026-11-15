#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/releases/ecf203835bb79ba9a631421b39acd04669048851a8894f86df79a0c534bf60af
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
exec python3 "$release/src/tools/a_solo_preflight.py" \
  --config /etc/payload_catch/a_action/flight.yaml \
  --action-config /etc/payload_catch/a_action/action.yaml \
  --host-profile /etc/payload_catch/a_action/host.yaml \
  --mavlink passive:eno1 \
  --out /home/nvidia/payload_catch_deploy/flight_logs/a_action_takeoff_correction_preflight_20261112.json
