#!/usr/bin/env bash
set -euo pipefail
test_root=/home/nvidia/a_action_mocap_test_20261111
release=/opt/payload_catch/a_action_releases/releases/0a53b428c7447d981239c14fe4512ce4e1ccf9c15ab52c1e55fab5cfa0418e6d
mkdir -p "$test_root"
tar -xzf /home/nvidia/a_action_mocap_direct_v2_20261111.tar.gz -C "$test_root"
mkdir -p "$test_root/report/a_action_20261105/ros"
sudo -n env \
  PX4_MSGS_SETUP=/opt/payload_catch/managed_20261016/px4_msgs_ws/install/setup.bash \
  PAYLOAD_CATCH_ACTION_SETUP="$release/ws/install/setup.bash" \
  PYTHONDONTWRITEBYTECODE=1 \
  /usr/bin/python3 "$test_root/tools/run_a_action_isolated.py"
