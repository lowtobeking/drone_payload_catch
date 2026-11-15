#!/usr/bin/env python3
from pathlib import Path
import shutil
import yaml

release = Path("/opt/payload_catch/a_action_releases/releases/383f308b21c303946d59f696b50dbe6613ea2c33fc0225e24797c3480a3adb64")
source = release / "src"
target = Path("/etc/payload_catch/a_action")
if target.exists():
    raise SystemExit("A action site directory exists; inspect before changing")
target.mkdir(mode=0o755, parents=True)
flight = yaml.safe_load((source / "config/a_action_flight.example.yaml").read_text(encoding="utf-8"))
flight.update(hostname="nvidia-desktop", board_serial="1612425621719",
              site_checked=False, payload_removed=False)
(target / "flight.yaml").write_text(yaml.safe_dump(flight, sort_keys=False), encoding="utf-8")
shutil.copy2(source / "config/a_action_solo.yaml", target / "action.yaml")
shutil.copy2("/home/nvidia/payload_catch_deploy/host/runtime.yaml", target / "host.yaml")
for path in target.iterdir():
    path.chmod(0o644)
print(target)
