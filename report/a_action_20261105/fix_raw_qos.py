from pathlib import Path
p=Path("payload_catch/a_action_node.py")
s=p.read_text(encoding="utf-8")
s=s.replace("from .servo_pwm import MockPWM, PWMWorker", "from .servo_pwm import MockPWM, PWMWorker\nfrom .px4_iface import qos_in")
old='''self.receive_raw, bus_qos())'''
assert s.count(old)==1
s=s.replace(old,'''self.receive_raw, qos_in())''',1)
p.write_text(s,encoding="utf-8")
p=Path("tools/a_solo_preflight.py")
s=p.read_text(encoding="utf-8")
old='''                from std_msgs.msg import String
                node.create_subscription(String, "/payload/mocap/a/raw_sample",
                    lambda m: action_watch.receive(json.loads(m.data)), 10)
'''
new='''                from std_msgs.msg import String
                from payload_catch.px4_iface import qos_in
                node.create_subscription(String, "/payload/mocap/a/raw_sample",
                    lambda m: action_watch.receive(json.loads(m.data)), qos_in())
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
