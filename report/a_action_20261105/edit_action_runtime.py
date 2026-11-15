from pathlib import Path

path = Path("payload_catch/a_action_runtime.py")
text = path.read_text(encoding="utf-8")
old = '''    def errors(self, px4_position, now=None):
        now = time.monotonic() if now is None else now
        if now - self.received > .15 or self.position is None:
            return ["planeA sample missing or stale"]
        measured = self.position
        expected = tuple(x / 1000 for x in self.geometry.expected_mocap_start_mm)
'''
new = '''    def flight_errors(self, px4_position, now=None):
        now = time.monotonic() if now is None else now
        if now - self.received > .15 or self.position is None:
            return ["planeA sample missing or stale"]
        if (len(px4_position) != 3
                or not all(math.isfinite(x) for x in px4_position)):
            return ["PX4 local position unavailable"]
        x, y, z = self.position
        expected_px4 = (y, x, -z + .16)
        if any(abs(a-b) > .20 for a, b in zip(px4_position, expected_px4)):
            return ["planeA / PX4 position disagreement"]
        return []

    def errors(self, px4_position, now=None):
        live = self.flight_errors(px4_position, now)
        if live:
            return live
        measured = self.position
        expected = tuple(x / 1000 for x in self.geometry.expected_mocap_start_mm)
'''
assert text.count(old) == 1
text = text.replace(old, new, 1)
old = '''        self.action_nonce = None

    def start(self, now, telemetry, errors):
'''
new = '''        self.action_nonce = None
        self.pwm_nonce = None
        self.pwm_receipt = None
        self.pwm_opened_at = None
        self.pwm_result = None

    def state(self, session, wall):
        data = super().state(session, wall)
        data.update(pwm_nonce=self.pwm_nonce, pwm_receipt=self.pwm_receipt,
                    pwm_opened_at=self.pwm_opened_at, pwm_result=self.pwm_result)
        return data

    def start(self, now, telemetry, errors):
'''
assert text.count(old) == 1
text = text.replace(old, new, 1)
path.write_text(text, encoding="utf-8")
