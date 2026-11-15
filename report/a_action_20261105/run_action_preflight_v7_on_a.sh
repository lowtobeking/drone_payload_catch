#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/releases/ac5727c6dc17b8f7b3a273ac3b2f5306a132793a5748c7743770b613f5bd9985
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
python3 "$release/src/tools/a_solo_preflight.py" \
  --config /etc/payload_catch/a_action/flight.yaml \
  --action-config /etc/payload_catch/a_action/action.yaml \
  --host-profile /etc/payload_catch/a_action/host.yaml \
  --mavlink passive:eno1 \
  --out /home/nvidia/payload_catch_deploy/flight_logs/a_action_preflight_20261106.json
