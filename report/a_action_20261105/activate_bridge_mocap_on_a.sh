#!/usr/bin/env bash
set -euo pipefail
base=/home/nvidia/payload_catch_deploy
service=payload-catch-mocap-a.service
sudo -n systemctl stop "$service"
trap 'sudo -n systemctl start "$service"' EXIT
/usr/bin/python3 "$base/current/src/tools/fleet_deploy.py" activate \
  --base "$base" --ground-confirmed \
  --release 0a53b428c7447d981239c14fe4512ce4e1ccf9c15ab52c1e55fab5cfa0418e6d
sudo -n systemctl start "$service"
sudo -n systemctl is-active "$service"
trap - EXIT
