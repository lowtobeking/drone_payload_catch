from pathlib import Path
p=Path("payload_catch/a_action_node.py")
s=p.read_text(encoding="utf-8")
old='''def trace_value(value):
    if isinstance(value, (list, tuple)):
'''
new='''def trace_value(value):
    if isinstance(value, dict):
        return {key: trace_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
