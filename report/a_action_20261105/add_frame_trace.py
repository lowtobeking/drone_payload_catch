from pathlib import Path
p=Path("payload_catch/a_action_node.py")
s=p.read_text(encoding="utf-8")
old='''        self.last_open_request = -math.inf
        if role == "supervisor" and self.execute:
'''
new='''        self.last_open_request = -math.inf
        self.declare_parameter("log_dir", "")
        self.trace = None
        log_dir = self.get_parameter("log_dir").value
        if self.execute and not log_dir:
            self.runtime_errors.append("A action log_dir required")
        elif log_dir:
            self.trace = (Path(log_dir) / ("a_action_" + role + "_" + self.session + ".jsonl")).open(
                "x", encoding="utf-8", buffering=1)
        if role == "supervisor" and self.execute:
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''        if errors:
            self.core.stop("; ".join(errors), now)
            return
        nonce = self.core.authorize_open(now)
'''
new='''        target = self.geometry.target_ned_m(self.core.origin)
        error = [a-b for a, b in zip(target, telemetry["position"])]
        speed = math.sqrt(sum(v*v for v in telemetry["velocity"]))
        if (math.hypot(*error[:2]) > self.geometry.waypoint_xy_tolerance_m
                or abs(error[2]) > self.geometry.waypoint_height_tolerance_m
                or speed > self.geometry.waypoint_speed_tolerance_m_s):
            errors.append("terminal position or speed not stable at PWM request")
        if errors:
            self.core.stop("; ".join(errors), now)
            return
        nonce = self.core.authorize_open(now)
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''        super().tick()
        if (self.role == "mission" and self.core.action_pending
'''
new='''        super().tick()
        if self.trace is not None:
            _, telemetry = self.health.observe()
            origin = self.core.origin if self.role == "supervisor" else self.peer.get("origin")
            target = None
            if origin is not None:
                target = self.geometry.target_ned_m(origin)
                if self.role == "mission" and self.core.last_phase == "TAKEOFF":
                    target = [origin[0], origin[1], target[2]]
            position = telemetry["position"]
            error = ([a-b for a,b in zip(target,position)] if target is not None else None)
            row = dict(monotonic_at=time.monotonic(), wall_at=self.wall_time(),
                       role=self.role, phase=(self.core.phase if self.role == "supervisor"
                                              else self.core.last_phase),
                       origin_ned_m=origin, target_ned_m=target, position_ned_m=position,
                       velocity_ned_m_s=telemetry["velocity"],
                       target_height_m=(origin[2]-target[2] if target is not None else None),
                       measured_height_m=(origin[2]-position[2] if origin is not None else None),
                       vertical_velocity_down_m_s=telemetry["velocity"][2],
                       position_error_ned_m=error,
                       reason=(self.core.reason if self.role == "supervisor" else
                               "; ".join(self.peer.get("health_errors", []))),
                       pwm_result=(self.core.pwm_result if self.role == "supervisor" else
                                   self.peer.get("pwm_result")))
            self.trace.write(json.dumps(row, allow_nan=False) + "\\n")
        if (self.role == "mission" and self.core.action_pending
'''
assert s.count(old)==1
s=s.replace(old,new,1)
old='''    def destroy_node(self):
        if self.pwm is not None:
            self.pwm.close()
            self.pwm = None
        return super().destroy_node()
'''
new='''    def destroy_node(self):
        if self.pwm is not None:
            self.pwm.close()
            self.pwm = None
        if self.trace is not None:
            self.trace.close()
        return super().destroy_node()
'''
assert s.count(old)==1
p.write_text(s.replace(old,new,1),encoding="utf-8")
p=Path("launch/a_action_solo_launch.py")
s=p.read_text(encoding="utf-8").replace('names = ("config", "action_config", "receipt", "source_root", "host_profile")','names = ("config", "action_config", "receipt", "source_root", "host_profile", "log_dir")')
p.write_text(s,encoding="utf-8")
p=Path("deploy/run_a_action_solo.sh")
s=p.read_text(encoding="utf-8")
s=s.replace('''mode="$6"
if [[ "$mode" == execute ]]; then''','''mode="$6"
log_dir="${A_ACTION_LOG_DIR:-/home/nvidia/payload_catch_deploy/flight_logs}"
mkdir -p "$log_dir"
if [[ "$mode" == execute ]]; then''')
s=s.replace('''    source_root:="$release/src" host_profile:="$profile" execute:="$execute"
''','''    source_root:="$release/src" host_profile:="$profile" log_dir:="$log_dir" execute:="$execute"
''')
p.write_text(s,encoding="utf-8")
p=Path("tools/check_a_action_ros.py")
s=p.read_text(encoding="utf-8")
s=s.replace('''        "-p", "action_config:="+action_cfg, "-p", "receipt:="+receipt,''','''        "-p", "action_config:="+action_cfg, "-p", "log_dir:="+str(Path(receipt).parent),
        "-p", "receipt:="+receipt,''')
p.write_text(s,encoding="utf-8")
