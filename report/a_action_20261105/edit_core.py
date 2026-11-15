from pathlib import Path

path = Path("/home/caolihao/drone_payload_catch/payload_catch/solo_validation.py")
text = path.read_text(encoding="utf-8")

def change(old, new):
    global text
    if text.count(old) != 1:
        raise RuntimeError("expected one match: " + old[:80])
    text = text.replace(old, new, 1)

change('SCOPE = "a_solo_no_payload_v1"\n',
       'SCOPE = "a_solo_no_payload_v1"\nACTION_SCOPE = "a_action_empty_claw_v1"\n')
change('              "deploy/run_a_solo.sh", "tools/a_solo_control.py", "tools/jetson_runtime.py", "tools/a_solo_runtime.py")\n',
       '              "deploy/run_a_solo.sh", "tools/a_solo_control.py", "tools/jetson_runtime.py", "tools/a_solo_runtime.py")\nACTION_CODE_FILES = CODE_FILES + ("payload_catch/a_action_geometry.py",\n    "payload_catch/a_action_mission.py", "payload_catch/a_action_runtime.py",\n    "payload_catch/a_action_pwm_node.py", "config/a_action_solo.yaml",\n    "launch/a_action_solo_launch.py", "deploy/run_a_action_solo.sh")\n')
change('def code_digest(root):\n    h = hashlib.sha256()\n    for name in CODE_FILES:\n',
       'def code_digest(root, *, action=False):\n    h = hashlib.sha256()\n    for name in ACTION_CODE_FILES if action else CODE_FILES:\n')
change('def receipt_errors(d, cfg, identity, fingerprint, wall):',
       'def receipt_errors(d, cfg, identity, fingerprint, wall, *, scope=SCOPE, action_digest=None):')
change('expected = dict(schema=SCOPE, scope=SCOPE, passed=True, drone_ids=[0],',
       'expected = dict(schema=scope, scope=scope, passed=True, drone_ids=[0],')
change('    out = [key + " mismatch" for key, val in expected.items() if d.get(key) != val]',
       '    if action_digest is not None:\n        expected["action_digest"] = action_digest\n    out = [key + " mismatch" for key, val in expected.items() if d.get(key) != val]')
path.write_text(text, encoding="utf-8")
