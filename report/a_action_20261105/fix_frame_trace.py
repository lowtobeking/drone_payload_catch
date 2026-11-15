from pathlib import Path
p=Path("payload_catch/a_action_node.py")
s=p.read_text(encoding="utf-8")
old='''class ActionNode(SoloNode):
'''
new='''def trace_value(value):
    if isinstance(value, (list, tuple)):
        return [trace_value(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class ActionNode(SoloNode):
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''            self.trace.write(json.dumps(row, allow_nan=False) + "\\n")
'''
new='''            self.trace.write(json.dumps(trace_value(row), allow_nan=False) + "\\n")
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
p=Path("tools/check_a_action_ros.py")
s=p.read_text(encoding="utf-8")
old='''            assert not result["release_events"]
            assert not any(topic.startswith("/px4_1/") for topic,_ in node.get_topic_names_and_types())
'''
new='''            assert not result["release_events"]
            traces = list(Path(temp).glob("a_action_*.jsonl"))
            assert len(traces) == 2
            for trace in traces:
                rows = [json.loads(line) for line in trace.read_text(encoding="utf-8").splitlines()]
                assert rows and all("target_height_m" in row and "vertical_velocity_down_m_s" in row
                                    and "position_error_ned_m" in row for row in rows)
            assert not any(topic.startswith("/px4_1/") for topic,_ in node.get_topic_names_and_types())
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
