#!/usr/bin/env bash
set -eo pipefail
source /home/nvidia/payload_catch_deploy/current/src/deploy/runtime_env.sh
source /home/nvidia/payload_catch_deploy/current/ws/install/setup.bash
python3 /home/nvidia/payload_catch_deploy/current/src/tools/fleet_deploy.py install \
  --bundle /home/nvidia/a_action_candidate_v4_20261106.tar.gz \
  --role a --base /home/nvidia/payload_catch_deploy \
  2>&1 | tee /home/nvidia/a_action_install_v2_20261106.log
