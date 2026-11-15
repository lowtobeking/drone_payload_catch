from pathlib import Path
p=Path("payload_catch/a_action_runtime.py")
s=p.read_text(encoding="utf-8")
old='''        self.pwm_result = None

    def state(self, session, wall):
'''
new='''        self.pwm_result = None
        self.pwm_open_count = 0

    def state(self, session, wall):
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''        data.update(pwm_nonce=self.pwm_nonce, pwm_receipt=self.pwm_receipt,
                    pwm_opened_at=self.pwm_opened_at, pwm_result=self.pwm_result)
'''
new='''        data.update(pwm_nonce=self.pwm_nonce, pwm_receipt=self.pwm_receipt,
                    pwm_opened_at=self.pwm_opened_at, pwm_result=self.pwm_result,
                    pwm_open_count=self.pwm_open_count)
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
p=Path("payload_catch/a_action_node.py")
s=p.read_text(encoding="utf-8")
old='''            self.core.pwm_nonce = nonce
            self.core.pwm_receipt = self.pwm_receipt
'''
new='''            self.core.pwm_nonce = nonce
            self.core.pwm_open_count += 1
            self.core.pwm_receipt = self.pwm_receipt
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
p=Path("tools/check_a_action_ros.py")
s=p.read_text(encoding="utf-8")
old='''                assert latest["pwm_result"] == "EMPTY_PWM_COMPLETED"
                assert latest["pwm_opened_at"] is not None
'''
new='''                assert latest["pwm_result"] == "EMPTY_PWM_COMPLETED"
                assert latest["pwm_opened_at"] is not None
                assert latest["pwm_open_count"] == 1
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''            assert not result["release_events"]
'''
new='''            if name != "normal":
                assert latest.get("pwm_open_count", 0) == 0
            assert not result["release_events"]
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
