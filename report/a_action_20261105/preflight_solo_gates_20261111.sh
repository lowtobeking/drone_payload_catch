#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/releases/c75e2bf8653e00a531735e8f56ed49e478305ee95a23fd0bbe7ef0f89e067d5c
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
exec python3 "$release/src/tools/a_solo_preflight.py" \
  --config /etc/payload_catch/a_action/flight.yaml \
  --action-config /etc/payload_catch/a_action/action.yaml \
  --host-profile /etc/payload_catch/a_action/host.yaml \
  --mavlink passive:eno1 \
  --out /home/nvidia/payload_catch_deploy/flight_logs/a_action_solo_gates_preflight_20261111.json
