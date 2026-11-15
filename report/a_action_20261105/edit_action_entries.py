from pathlib import Path

root = Path(".")
path = root / "payload_catch/solo_validation.py"
text = path.read_text(encoding="utf-8")
old = '''ACTION_CODE_FILES = CODE_FILES + ("payload_catch/a_action_geometry.py",
    "payload_catch/a_action_mission.py", "payload_catch/a_action_runtime.py",
    "payload_catch/a_action_pwm_node.py", "config/a_action_solo.yaml",
    "launch/a_action_solo_launch.py", "deploy/run_a_action_solo.sh")
'''
new = '''ACTION_CODE_FILES = CODE_FILES + ("payload_catch/a_action_geometry.py",
    "payload_catch/a_action_mission.py", "payload_catch/a_action_runtime.py",
    "payload_catch/a_action_node.py", "payload_catch/servo_pwm.py",
    "config/a_action_solo.yaml", "config/a_action_flight.example.yaml",
    "launch/a_action_solo_launch.py", "deploy/run_a_action_solo.sh",
    "tools/a_action_control.py", "setup.py")
'''
assert text.count(old) == 1
path.write_text(text.replace(old, new, 1), encoding="utf-8")

src = (root / "tools/a_solo_control.py").read_text(encoding="utf-8")
src = src.replace('from payload_catch.solo_validation import SCOPE',
                  'from payload_catch.solo_validation import ACTION_SCOPE as SCOPE')
src = src.replace('from payload_catch.solo_validation_node import bus_qos, TOPIC',
                  'from payload_catch.solo_validation_node import bus_qos\n    TOPIC = "/a_action/"')
src = src.replace('"A_ONLY_TAKEOFF"', '"A_ONLY_EMPTY_ACTION"')
src = src.replace('a_solo_operator_', 'a_action_operator_')
src = src.replace('("scope","session","config_digest","code_digest")',
                  '("scope","session","config_digest","code_digest","action_digest")')
(root / "tools/a_action_control.py").write_text(src, encoding="utf-8")

path = root / "setup.py"
text = path.read_text(encoding="utf-8")
old = "            'a_solo_validation = payload_catch.solo_validation_node:main',"
new = old + "\n            'a_action_solo = payload_catch.a_action_node:main',"
assert text.count(old) == 1
path.write_text(text.replace(old, new, 1), encoding="utf-8")

path = root / "deploy/run_a_action_solo.sh"
text = path.read_text(encoding="utf-8")
old = '''fleet_base="${FLEET_BASE:-/home/nvidia/payload_catch_deploy}"
exec 9>'''
new = '''fleet_base="${FLEET_BASE:-/home/nvidia/payload_catch_deploy}"
export FLEET_BASE="$fleet_base"
exec 9>'''
assert text.count(old) == 1
path.write_text(text.replace(old, new, 1), encoding="utf-8")
