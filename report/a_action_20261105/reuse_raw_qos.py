from pathlib import Path

node=Path("payload_catch/a_action_node.py")
s=node.read_text(encoding="utf-8")
old="from std_msgs.msg import String\n"
new=("from std_msgs.msg import String\n"
     "from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy\n")
assert s.count(old)==1
s=s.replace(old,new,1)
s=s.replace("from .px4_iface import qos_in\n","",1)
old='''        self.create_subscription(String, "/payload/mocap/a/raw_sample",
                                 self.receive_raw, qos_in())
'''
new='''        raw_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(String, "/payload/mocap/a/raw_sample",
                                 self.receive_raw, raw_qos)
'''
assert s.count(old)==1
node.write_text(s.replace(old,new,1),encoding="utf-8")

preflight=Path("tools/a_solo_preflight.py")
s=preflight.read_text(encoding="utf-8")
old='''                from std_msgs.msg import String
                from payload_catch.px4_iface import qos_in
                node.create_subscription(String, "/payload/mocap/a/raw_sample",
                    lambda m: action_watch.receive(json.loads(m.data)), qos_in())
'''
new='''                from std_msgs.msg import String
                from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
                raw_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     durability=DurabilityPolicy.VOLATILE)
                node.create_subscription(String, "/payload/mocap/a/raw_sample",
                    lambda m: action_watch.receive(json.loads(m.data)), raw_qos)
'''
assert s.count(old)==1
preflight.write_text(s.replace(old,new,1),encoding="utf-8")
