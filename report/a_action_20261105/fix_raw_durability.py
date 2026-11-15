from pathlib import Path
for name in ("payload_catch/a_action_node.py", "tools/a_solo_preflight.py"):
    p=Path(name)
    s=p.read_text(encoding="utf-8")
    assert s.count("qos_in") == 2
    p.write_text(s.replace("qos_in", "qos_out"),encoding="utf-8")
