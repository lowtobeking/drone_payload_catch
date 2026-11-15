#!/usr/bin/env python3
"""Revalidate pin33 on each boot and hold PWM mux with output disabled."""
from pathlib import Path
import fcntl
import hashlib
import importlib.util
import json
import os
import shutil
import subprocess
import sys

BASE = Path("/home/nvidia/pwm_pin33_safety")
SERIAL = "1612425621719"
FILES = ("pin33_register_original.json", "temporary_state.json",
         "manifest.json", "pin33_pwm_safe.py")


def fail(message):
    raise RuntimeError(message)


def check_owner(path):
    st = path.stat()
    if path.is_symlink() or st.st_uid != 0 or st.st_mode & 0o022:
        fail("unsafe owner or permissions: " + str(path))


def main():
    if os.geteuid() != 0:
        fail("root required")
    for path in (BASE, *(BASE / name for name in FILES)):
        check_owner(path)
    if Path("/proc/device-tree/serial-number").read_bytes().rstrip(b"\0").decode() != SERIAL:
        fail("wrong Jetson serial")
    compatible = Path("/proc/device-tree/compatible").read_bytes()
    if b"nvidia,p3768-0000+p3767-0001\0" not in compatible or b"nvidia,tegra234\0" not in compatible:
        fail("wrong Jetson board")
    spec = importlib.util.spec_from_file_location("pin33_safe", BASE / "pin33_pwm_safe.py")
    safe = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(safe)
    with Path("/run/pwm-pin33-config.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if (BASE / "flight_pwm_state.json").exists():
            fail("flight PWM journal present")
        for path in Path("/proc").glob("[0-9]*/cmdline"):
            try:
                names = [Path(arg.decode(errors="ignore")).name
                         for arg in path.read_bytes().split(b"\0") if arg]
            except (OSError, ProcessLookupError):
                continue
            if any(name in ("a_node", "b_node", "payload_servo",
                            "safety_supervisor", "a_solo_supervisor",
                            "a_action_supervisor") for name in names):
                fail("flight task active")
        safe.boot_unchanged()
        boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        saved = safe.original()
        if saved["address"] != safe.ADDRESS or saved["value"] != 0x54:
            fail("invalid original pad baseline")
        chip = safe.chip()
        pwm = chip / "pwm0"
        state_path = safe.STATE
        old_state = json.loads(state_path.read_text(encoding="utf-8")) if state_path.exists() else None
        if saved["boot_id"] == boot:
            safe.verify_board()
            if (not old_state or old_state.get("boot_id") != boot
                    or old_state.get("purpose") != "operator_requested_PWM_mode_hold"
                    or old_state.get("output_enabled") is not False
                    or not pwm.exists() or safe.register() != 0x405):
                fail("current boot PWM state differs; manual inspection required")
            values = {key: (pwm / key).read_text().strip()
                      for key in ("period", "duty_cycle", "enable", "polarity")}
            if values != dict(period="20000000", duty_cycle="0",
                              enable="0", polarity="normal"):
                fail("current boot PWM output is not idle")
            print(json.dumps(dict(result="already_ready", boot_id=boot, pwm=values)))
            return
        if (not old_state or old_state.get("boot_id") != saved["boot_id"]
                or old_state.get("purpose") != "operator_requested_PWM_mode_hold"
                or old_state.get("output_enabled") is not False):
            fail("previous boot state is not the expected idle mode hold")
        if safe.register() != 0x54 or pwm.exists() or old_state.get("chip") != str(chip):
            fail("pad/channel not at reboot baseline")
        gpio = subprocess.run(["gpioinfo", "gpiochip0"], capture_output=True,
                              text=True, check=True, timeout=5).stdout
        line = next(line for line in gpio.splitlines() if '"PH.00"' in line)
        if "unused" not in line or "[used]" in line:
            fail("PH.00 is occupied")
        pinconf = Path("/sys/kernel/debug/pinctrl/2430000.pinmux/pinconf-groups").read_text()
        entry = pinconf.split("(soc_gpio21_ph0):", 1)[1].split("\n133 ", 1)[0]
        if not all(value in entry for value in
                   ("function=rsvd0", "tristate=1", "enable-input=1", "gpio-mode=0")):
            fail("unexpected PH.00 pinconf")
        archive = BASE / ("boot_mode_" + boot)
        archive.mkdir(mode=0o700)
        for name in FILES:
            shutil.copy2(BASE / name, archive / name)
        (archive / "before.json").write_text(json.dumps(dict(
            boot_id=boot, old_boot_id=saved["boot_id"], register="0x54",
            channel_exported=False, gpio_line=line), indent=2), encoding="utf-8")
        new = dict(saved)
        new.pop("revalidated_at", None)
        new.update(boot_id=boot, revalidated_from=saved["boot_id"],
                   revalidation_archive=str(archive),
                   revalidated_at_boot_uptime_s=float(
                       Path("/proc/uptime").read_text().split()[0]))
        changed = False
        try:
            temporary = BASE / "pin33_register_original.json.boot.tmp"
            temporary.write_text(json.dumps(new, indent=2), encoding="utf-8")
            os.chmod(temporary, 0o600)
            temporary.replace(BASE / "pin33_register_original.json")
            changed = True
            state_path.unlink()
            safe.prepare()
            state = json.loads(state_path.read_text(encoding="utf-8"))
            state.update(purpose="operator_requested_PWM_mode_hold",
                         output_enabled=False, auto_restore=False)
            state_path.write_text(json.dumps(state, indent=2), encoding="utf-8")
            os.chmod(state_path, 0o600)
            safe.register((new["value"] & ~safe.MASK) | safe.PWM_BITS)
            values = {key: (pwm / key).read_text().strip()
                      for key in ("period", "duty_cycle", "enable", "polarity")}
            if safe.register() != 0x405 or values != dict(
                    period="20000000", duty_cycle="0", enable="0", polarity="normal"):
                fail("PWM mode readback mismatch")
            (archive / "after.json").write_text(json.dumps(dict(
                boot_id=boot, register="0x405", pwm=values), indent=2), encoding="utf-8")
            print(json.dumps(dict(result="ready_no_output", boot_id=boot,
                                  archive=str(archive), pwm=values)))
        except BaseException:
            if changed:
                try:
                    if state_path.exists() and json.loads(state_path.read_text()).get("boot_id") == boot:
                        safe.restore()
                    if safe.register() != 0x54 or pwm.exists():
                        fail("rollback hardware state differs")
                    shutil.copy2(archive / "pin33_register_original.json",
                                 BASE / "pin33_register_original.json")
                    shutil.copy2(archive / "temporary_state.json", state_path)
                except BaseException as rollback_error:
                    print("ROLLBACK REQUIRES INSPECTION: " + repr(rollback_error),
                          file=sys.stderr)
            raise


if __name__ == "__main__":
    main()
