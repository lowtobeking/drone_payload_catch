#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /opt/payload_catch/managed_20261016/px4_msgs_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec /usr/bin/python3 /opt/payload_catch/managed_20261016/bin/fleet_deploy_action_installer.py install \
  --bundle /home/nvidia/a_action_takeoff_correction_20261112.tar.gz \
  --role a --base /opt/payload_catch/a_action_releases
