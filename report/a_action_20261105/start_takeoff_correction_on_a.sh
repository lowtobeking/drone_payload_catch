#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/current
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
sudo -n /bin/bash /home/nvidia/preflight_takeoff_correction_on_a.sh \
  > /home/nvidia/payload_catch_deploy/flight_logs/preflight_takeoff_correction_start_20261112.json
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
sleep 4
python3 "$release/src/tools/a_action_control.py" status \
  > /home/nvidia/payload_catch_deploy/flight_logs/action_takeoff_correction_status_before_start_20261112.json
python3 "$release/src/tools/a_action_control.py" start \
  --confirm A_ONLY_EMPTY_ACTION
