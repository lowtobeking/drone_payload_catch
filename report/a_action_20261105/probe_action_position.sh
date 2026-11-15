#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/releases/ac5727c6dc17b8f7b3a273ac3b2f5306a132793a5748c7743770b613f5bd9985
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
timeout 6 ros2 topic echo --once --full-length /payload/mocap/a/raw_sample std_msgs/msg/String --qos-reliability best_effort --qos-durability volatile
timeout 6 ros2 topic echo --once --full-length /payload/mocap/a/bridge_status std_msgs/msg/String
timeout 6 ros2 topic echo --once --full-length /fmu/out/vehicle_local_position px4_msgs/msg/VehicleLocalPosition --qos-reliability best_effort --qos-durability transient_local
