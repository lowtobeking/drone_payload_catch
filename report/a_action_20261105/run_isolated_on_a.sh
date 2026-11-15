#!/usr/bin/env bash
set -eo pipefail
release=/home/nvidia/payload_catch_deploy/releases/bf22fc7f0321369d17abf54d7f5495da66446c9c78b8078eb9ca76280089abf3
source /home/nvidia/payload_catch_deploy/current/src/deploy/runtime_env.sh
source "$release/ws/install/setup.bash"
mkdir -p "$release/src/report/a_action_20261105/ros"
sudo -n /usr/bin/env PX4_MSGS_SETUP="$PX4_MSGS_SETUP" \
  /usr/bin/python3 "$release/src/tools/run_a_action_isolated.py" \
  2>&1 | tee /home/nvidia/a_action_ros_isolated_20261106.log
