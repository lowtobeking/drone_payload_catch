#!/usr/bin/env bash
set -eo pipefail
release=/home/nvidia/payload_catch_deploy/current
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
exec python3 "$release/src/tools/recover_a_mocap.py"
