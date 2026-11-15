#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/releases/165f25701ea266f2109d6088d5d706e583e981d39064c739b51a696aa063d98c
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
exec python3 "$release/src/tools/a_solo_preflight.py" \
  --config /etc/payload_catch/a_action/flight.yaml \
  --action-config /etc/payload_catch/a_action/action.yaml \
  --host-profile /etc/payload_catch/a_action/host.yaml \
  --mavlink passive:eno1 \
  --out /home/nvidia/payload_catch_deploy/flight_logs/a_action_terminal_hold_preflight_20261113.json
