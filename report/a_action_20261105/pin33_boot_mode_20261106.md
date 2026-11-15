# A pin33 boot PWM mode, 2026-11-06

The A aircraft is Jetson serial 1612425621719. Its primary extlinux entry does
not select the DTB stored under /boot/dtb, so this change does not modify the
kernel, device tree, extlinux, or boot files.

Installed root-owned files:
- /opt/payload_catch/managed_20261016/bin/pin33_boot_mode.py
- /etc/systemd/system/pin33-boot-mode.service (enabled)

On each boot, the service checks the board serial and compatible strings,
protected files, boot-file hashes, original pad value 0x54, free PH.00 GPIO,
unexported 32c0000.pwm channel, and absence of flight PWM ownership. It archives
the previous boot's baseline and idle state, binds the new baseline to the new
boot ID, exports PWM at 20 ms with duty=0 and enable=0, then sets pad 0x405.
If checks fail, it refuses the change. It never requests a nonzero duty or
enables PWM output.

Reboot evidence: boot 417a792d-eedc-4e24-bba5-7227ea95969a and then boot
3a36fd6b-0f77-43d0-b833-c7bd0734eaa0 both have root archives with
after.json showing pad 0x405, period 20000000, duty 0, enable 0. The second
boot's service exited 0. Current status readback independently confirms those
values and active agent, relay, and mocap services. Why a second reboot occurred
was not established. There was a period with no SSH response; both .5 and .101
later recovered. No evidence shows a kernel crash.

The early boot clock was not synchronized, so the second archive was initially
named with a 1970 timestamp. The installed script was then updated to name
future archives by boot ID and record boot uptime instead of wall time. The
updated version passed an already-ready service restart on the current boot;
its new-boot branch has not been exercised after that timestamp-only change.

The source JetsonPWM driver was updated to adopt an existing protected idle PWM
mode and return it to duty=0, enable=0. A root-owned candidate on A completed
a no-output prepare/close hardware test; no open command was issued. The
candidate file was removed. The flight source change has not been built or
selected as current; the current release remains
b06de93bf27710573f27016acff8023e3019347f7ae63308bdf9e3ec93352516.
This boot-mode work does not authorize the A action mission or servo output.

Read-only status:
  sudo -n systemctl status pin33-boot-mode.service --no-pager
  sudo -n python3 /home/nvidia/pwm_pin33_safety/pin33_pwm_safe.py status

Rollback, only while landed, disarmed and with no PWM/flight owner:
  sudo -n systemctl disable --now pin33-boot-mode.service
  sudo -n python3 /home/nvidia/pwm_pin33_safety/pin33_pwm_safe.py restore

The restore command returns pad 0x54 and unexports the PWM channel. The
root-owned archives should remain for audit. Disabling the service means the
next reboot will retain the normal boot pad configuration.
