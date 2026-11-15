#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/releases/383f308b21c303946d59f696b50dbe6613ea2c33fc0225e24797c3480a3adb64
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
python3 "$release/src/tools/a_solo_preflight.py" \
  --config /etc/payload_catch/a_action/flight.yaml \
  --action-config /etc/payload_catch/a_action/action.yaml \
  --host-profile /etc/payload_catch/a_action/host.yaml \
  --mavlink passive:eno1 \
  --out /home/nvidia/payload_catch_deploy/flight_logs/a_action_preflight_20261106.json
