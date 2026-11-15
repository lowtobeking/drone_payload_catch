from pathlib import Path

root = Path(".")
text = (root / "tools/check_a_solo_ros.py").read_text(encoding="utf-8")
replacements = (
    ("payload_catch.solo_validation_node import SoloNode, test_isolation",
     "payload_catch.solo_validation_node import test_isolation\n    from payload_catch.a_action_node import ActionNode"),
    ("role, cfg, receipt, mode, identity = sys.argv[2:]",
     "role, cfg, action_cfg, receipt, mode, identity = sys.argv[2:]"),
    ('"-p", "receipt:="+receipt,',
     '"-p", "action_config:="+action_cfg, "-p", "receipt:="+receipt,'),
    ("node = SoloNode(role, test_context=", "node = ActionNode(role, test_context="),
    ("from payload_catch.solo_validation import SoloConfig, SCOPE, code_digest",
     "from payload_catch.solo_validation import SoloConfig, ACTION_SCOPE as SCOPE, code_digest\n    from payload_catch.a_action_geometry import load_action_geometry\n    from payload_catch.a_action_runtime import action_digest"),
    ("from payload_catch.solo_validation_node import KINDS, TOPIC, bus_qos",
     "from payload_catch.solo_validation_node import KINDS, bus_qos\n    TOPIC = \"/a_action/\""),
    ('height_m=.5,hover_s=2.,\n        climb_speed=.5,takeoff_timeout_s=10.',
     'height_m=1.,hover_s=2.,\n        climb_speed=.3,xy_speed=.3,radius_m=2.8,max_height_m=1.5,\n        takeoff_timeout_s=25.,max_flight_s=90.'),
    ('pos, vel, target = [0.,0.,0.], [0.,0.,0.], [0.,0.,0.]',
     'origin = [-.026, 2.576, -.13]\n    pos, vel, target = list(origin), [0.,0.,0.], [0.,0.,0.]'),
    ('("scope","session","config_digest","code_digest")',
     '("scope","session","config_digest","code_digest","action_digest")'),
    ('    requestpub = node.create_publisher(String, TOPIC+"request",bus_qos())',
     '    requestpub = node.create_publisher(String, TOPIC+"request",bus_qos())\n    rawpub = node.create_publisher(String, "/payload/mocap/a/raw_sample", bus_qos())'),
    ('with tempfile.TemporaryDirectory(prefix="a-solo-",dir=report) as temp:',
     'with tempfile.TemporaryDirectory(prefix="a-action-",dir=report) as temp:'),
    ('cfgpath, receiptpath = Path(temp)/"config.yaml",Path(temp)/"receipt.json"',
     'cfgpath, actionpath, receiptpath = (Path(temp)/"config.yaml",\n                Path(temp)/"action.yaml", Path(temp)/"receipt.json")'),
    ('            d=fake_receipt(cfg)',
     '            actionpath.write_bytes((ROOT/"config/a_action_solo.yaml").read_bytes())\n            geometry=load_action_geometry(actionpath)\n            d=fake_receipt(cfg)\n            d.update(schema=SCOPE,scope=SCOPE,action_digest=action_digest(actionpath))'),
    ('code_digest=code_digest(ROOT)', 'code_digest=code_digest(ROOT,action=True)'),
    ('role,str(cfgpath),str(receiptpath),"false"',
     'role,str(cfgpath),str(actionpath),str(receiptpath),"false"'),
    ('if pos[2]>=0:\n                        pos[2],armed=0.,False',
     'if pos[2]>=origin[2]:\n                        pos[2],armed=origin[2],False'),
    ('                    for key,(cls,_) in KINDS.items():',
     '''                    raw = dict(schema=1,tracker="planeA",sensor=0,frame="world",
                        server_stamp_us=int(time.time()*1e6),
                        receive_monotonic_us=int(time.monotonic()*1e6),
                        position=[pos[1],pos[0],.16-pos[2]])
                    rawpub.publish(String(data=json.dumps(raw)))
                    for key,(cls,_) in KINDS.items():'''),
    ('request("start",confirm="A_ONLY_TAKEOFF")',
     'request("start",confirm="A_ONLY_EMPTY_ACTION")'),
    ('assert max(abs(pos[0]),abs(pos[1]))<.01',
     'assert abs(pos[0]-origin[0])<.2 and abs(pos[1]-(origin[1]-2.))<.2 if name=="normal" else True'),
    ('assert "FLY" in result["phases"]\n                assert result["setpoints"]>20',
     'assert "FLY" in result["phases"]\n                assert result["setpoints"]>20\n                assert latest["pwm_result"] == "EMPTY_PWM_COMPLETED"\n                assert latest["pwm_opened_at"] is not None'),
    ('report=ROOT/"report/a_solo_validation_20261019"',
     'report=ROOT/"report/a_action_20261105/ros"\n    report.mkdir(parents=True,exist_ok=True)'),
    ('print("A_SOLO_ROS"', 'print("A_ACTION_ROS"'),
)
for old, new in replacements:
    if text.count(old) != 1:
        raise RuntimeError("expected one match: " + old[:80])
    text = text.replace(old, new, 1)
(root / "tools/check_a_action_ros.py").write_text(text, encoding="utf-8")
