#!/usr/bin/env bash
set -eo pipefail
if [[ $# != 6 || ! "$6" =~ ^(check|execute)$ ]]; then
    echo 'Usage: run_a_action_solo.sh FLIGHT.yaml ACTION.yaml RECEIPT.json HOST.yaml RELEASE check|execute' >&2
    exit 2
fi
flight="$(realpath "$1")"
action="$(realpath "$2")"
receipt="$(realpath -m "$3")"
profile="$(realpath "$4")"
release="$(realpath "$5")"
mode="$6"
log_dir="${A_ACTION_LOG_DIR:-/home/nvidia/payload_catch_deploy/flight_logs}"
mkdir -p "$log_dir"
if [[ "$mode" == execute ]]; then
    [[ $EUID == 0 && "$release" == /opt/payload_catch/* ]] || {
        echo 'Execution requires a protected root-owned /opt release' >&2; exit 1;
    }
    [[ "$(stat -c %u "$release")" == 0 && "$(stat -c %a "$release")" == 755 ]] || {
        echo 'Unsafe action release owner/mode' >&2; exit 1;
    }
    systemctl is-active --quiet payload-catch-mocap-a.service || {
        echo 'A mocap bridge service is not active' >&2; exit 1;
    }
fi
fleet_base="${FLEET_BASE:-/home/nvidia/payload_catch_deploy}"
export FLEET_BASE="$fleet_base"
exec 9>"$fleet_base/mission.lock"
flock -n 9 || { echo 'A/dual mission already running' >&2; exit 1; }
[[ "$(cat "$fleet_base/ROLE")" == a && "$(cat "$release/ROLE")" == a ]] || {
    echo 'A role required' >&2; exit 1;
}
[[ -f "$release/BUILT" ]] || { echo 'Release not built' >&2; exit 1; }
source "$release/src/deploy/runtime_env.sh"
source "$release/ws/install/setup.bash"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python3 "$release/src/tools/fleet_deploy.py" verify "$release/src"
execute=false
[[ "$mode" == execute ]] && execute=true
exec ros2 launch payload_catch a_action_solo_launch.py \
    config:="$flight" action_config:="$action" receipt:="$receipt" \
    source_root:="$release/src" host_profile:="$profile" log_dir:="$log_dir" execute:="$execute"
