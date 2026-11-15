#!/usr/bin/env python3
"""Check flight PWM adoption/return without emitting a pulse."""
import importlib.util
import json
from pathlib import Path

MODULE = Path("/opt/payload_catch/managed_20261016/bin/pin33_servo_pwm_candidate.py")
spec = importlib.util.spec_from_file_location("pin33_servo_candidate", MODULE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
driver = module.JetsonPWM()
pwm = Path("/sys/class/pwm/pwmchip2/pwm0")
driver.prepare(20_000_000)
try:
    assert driver.held and driver.owned
    assert driver.register() == 0x405
    assert (pwm / "enable").read_text().strip() == "0"
    assert (pwm / "duty_cycle").read_text().strip() == "0"
finally:
    driver.close()
assert not driver.journal.exists()
assert driver.register() == 0x405
assert (pwm / "enable").read_text().strip() == "0"
assert (pwm / "duty_cycle").read_text().strip() == "0"
print(json.dumps({"result": "adopt_return_no_output", "register": "0x405",
                  "period_ns": int((pwm / "period").read_text()),
                  "duty_ns": int((pwm / "duty_cycle").read_text()),
                  "enabled": (pwm / "enable").read_text().strip()}))
