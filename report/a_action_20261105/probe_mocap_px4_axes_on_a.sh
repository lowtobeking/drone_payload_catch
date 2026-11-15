#!/usr/bin/env bash
set -eo pipefail
release=/opt/payload_catch/a_action_releases/current
export FLEET_HOST_PROFILE=/etc/payload_catch/a_action/host.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
timeout 6 ros2 topic echo --once --full-length /payload/mocap/a/odometry_preview px4_msgs/msg/VehicleOdometry --qos-reliability best_effort --qos-durability volatile
timeout 6 ros2 topic echo --once --full-length /fmu/out/vehicle_local_position px4_msgs/msg/VehicleLocalPosition --qos-reliability best_effort --qos-durability transient_local
