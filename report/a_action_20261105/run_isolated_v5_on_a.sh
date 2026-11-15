#!/usr/bin/env bash
set -eo pipefail
release=/home/nvidia/payload_catch_deploy/releases/383f308b21c303946d59f696b50dbe6613ea2c33fc0225e24797c3480a3adb64
source /home/nvidia/payload_catch_deploy/current/src/deploy/runtime_env.sh
source "$release/ws/install/setup.bash"
mkdir -p "$release/src/report/a_action_20261105/ros"
sudo -n /usr/bin/env PX4_MSGS_SETUP="$PX4_MSGS_SETUP" \
  /usr/bin/python3 "$release/src/tools/run_a_action_isolated.py" \
  2>&1 | tee /home/nvidia/a_action_ros_isolated_20261106.log
