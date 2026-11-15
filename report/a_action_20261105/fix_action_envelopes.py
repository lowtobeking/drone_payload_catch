from pathlib import Path
path=Path("payload_catch/a_action_node.py")
text=path.read_text(encoding="utf-8")
old='''        if data.get("action") != "open":
            return super().receive_request(msg)
'''
new='''        if not isinstance(data, dict):
            return
        if data.get("action") != "open":
            return super().receive_request(msg)
'''
assert text.count(old)==1
path.write_text(text.replace(old,new,1),encoding="utf-8")
path=Path("payload_catch/a_action_runtime.py")
text=path.read_text(encoding="utf-8")
old='''        try:
            if (data.get("schema"), data.get("tracker"), data.get("sensor"),
'''
new='''        try:
            if not isinstance(data, dict):
                raise ValueError("planeA sample must be an object")
            if (data.get("schema"), data.get("tracker"), data.get("sensor"),
'''
assert text.count(old)==1
path.write_text(text.replace(old,new,1),encoding="utf-8")
