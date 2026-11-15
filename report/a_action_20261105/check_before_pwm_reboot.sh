#!/usr/bin/env bash
set -eo pipefail
source /home/nvidia/payload_catch_deploy/current/src/deploy/runtime_env.sh
source /home/nvidia/payload_catch_deploy/current/ws/install/setup.bash
python3 /home/nvidia/payload_catch_deploy/current/src/tools/jetson_runtime.py check --profile /home/nvidia/payload_catch_deploy/host/runtime.yaml --role a --seconds 4
