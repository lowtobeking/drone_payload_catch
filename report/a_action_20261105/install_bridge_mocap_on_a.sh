#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /opt/payload_catch/managed_20261016/px4_msgs_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec /usr/bin/python3 /home/nvidia/payload_catch_deploy/current/src/tools/fleet_deploy.py install \
  --bundle /home/nvidia/a_action_mocap_direct_v2_20261111.tar.gz \
  --role a --base /home/nvidia/payload_catch_deploy
