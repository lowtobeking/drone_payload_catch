#!/usr/bin/env bash
set -eo pipefail
release=/home/nvidia/payload_catch_deploy/releases/8bd38e64deb8113e0aaa95b26195552acbb5148ca3c0806dfa87279984a1892d
source /home/nvidia/payload_catch_deploy/current/src/deploy/runtime_env.sh
source "$release/ws/install/setup.bash"
mkdir -p "$release/src/report/a_action_20261105/ros"
sudo -n /usr/bin/env PX4_MSGS_SETUP="$PX4_MSGS_SETUP" \
  /usr/bin/python3 "$release/src/tools/run_a_action_isolated.py" \
  2>&1 | tee /home/nvidia/a_action_ros_isolated_20261106.log
