from pathlib import Path
p=Path("tools/check_a_action_ros.py")
s=p.read_text(encoding="utf-8")
old='''                if latest.get("phase")=="FLY" and not injected:
                    if name=="operator_stop":
'''
new='''                if name=="pwm_unstable" and latest.get("pwm_open_count")==1 and not injected:
                    pos[0]=origin[0]+.5
                    injected=True
                if latest.get("phase")=="FLY" and not injected and name!="pwm_unstable":
                    if name=="operator_stop":
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''                if name in ("normal","operator_stop","task_loss") and phase=="DONE":
'''
new='''                if name in ("normal","operator_stop","task_loss","pwm_unstable") and phase=="DONE":
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''            if name in ("normal","operator_stop","task_loss"):
'''
new='''            if name in ("normal","operator_stop","task_loss","pwm_unstable"):
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''            if name != "normal":
                assert latest.get("pwm_open_count", 0) == 0
'''
new='''            if name=="pwm_unstable":
                assert latest["pwm_open_count"] == 1
                assert latest["pwm_result"] == "PWM interrupted by flight fault"
            elif name != "normal":
                assert latest.get("pwm_open_count", 0) == 0
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''        "missing","low_battery","conflict","check_only","normal","operator_stop","task_loss","manual")
'''
new='''        "missing","low_battery","conflict","check_only","normal","operator_stop","task_loss","manual","pwm_unstable")
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
