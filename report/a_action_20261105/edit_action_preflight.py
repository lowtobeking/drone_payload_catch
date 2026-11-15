from pathlib import Path

path = Path("tools/a_solo_preflight.py")
text = path.read_text(encoding="utf-8")

def change(old, new):
    global text
    if text.count(old) != 1:
        raise RuntimeError("expected one match: " + old[:80])
    text = text.replace(old, new, 1)

change("from payload_catch.solo_validation import SCOPE, load_config, code_digest, preflight_errors, parameter_issues",
       "from payload_catch.solo_validation import SCOPE, ACTION_SCOPE, load_config, code_digest, preflight_errors, parameter_issues")
change('''    ap.add_argument("--out", required=True)
    args = ap.parse_args()
''',
       '''    ap.add_argument("--out", required=True)
    ap.add_argument("--action-config", help="A-only empty-claw action geometry")
    args = ap.parse_args()
    scope = ACTION_SCOPE if args.action_config else SCOPE
''')
change('''    write_report(args.out, dict(schema=SCOPE, passed=False, checked_at=time.time(),
''',
       '''    write_report(args.out, dict(schema=scope, passed=False, checked_at=time.time(),
''')
change('''        cfg = load_config(args.config)
        from payload_catch.solo_validation_node import AHealth, local_identity, check_runtime
''',
       '''        cfg = load_config(args.config)
        action_watch = None
        action_hash = None
        if args.action_config:
            from payload_catch.a_action_geometry import load_action_geometry
            from payload_catch.a_action_runtime import ActionRawWatch, action_digest
            geometry = load_action_geometry(args.action_config)
            action_watch = ActionRawWatch(geometry)
            action_hash = action_digest(args.action_config)
            if (cfg.height_m != geometry.height_above_takeoff_m
                    or cfg.radius_m < abs(geometry.travel_mocap_x_m)
                                       + geometry.corridor_end_margin_m):
                raise ValueError("A action flight config does not cover geometry")
        from payload_catch.solo_validation_node import AHealth, local_identity, check_runtime
''')
change('''            health = AHealth(node)
            deadline, good_since, live_errors = time.monotonic()+8, None, ["no A telemetry"]
''',
       '''            health = AHealth(node)
            if action_watch is not None:
                from std_msgs.msg import String
                node.create_subscription(String, "/payload/mocap/a/raw_sample",
                    lambda m: action_watch.receive(json.loads(m.data)), 10)
            deadline, good_since, live_errors = time.monotonic()+8, None, ["no A telemetry"]
''')
change('''                live_errors = preflight_errors(snapshot, telemetry, cfg)
                if live_errors:
''',
       '''                live_errors = preflight_errors(snapshot, telemetry, cfg)
                if action_watch is not None:
                    live_errors += action_watch.errors(telemetry["position"])
                if live_errors:
''')
change('''        report = dict(schema=SCOPE, scope=SCOPE, passed=not errors, checked_at=time.time(),
''',
       '''        report = dict(schema=scope, scope=scope, passed=not errors, checked_at=time.time(),
''')
change('''            release_allowed=False, config_digest=cfg.digest, code_digest=code_digest(ROOT),
''',
       '''            release_allowed=False, config_digest=cfg.digest,
            code_digest=code_digest(ROOT, action=bool(args.action_config)),
''')
change('''            params_sha256=hashlib.sha256(json.dumps(parameters, sort_keys=True,
                allow_nan=False).encode()).hexdigest(), issues=errors, parameter_checks=rows)
''',
       '''            params_sha256=hashlib.sha256(json.dumps(parameters, sort_keys=True,
                allow_nan=False).encode()).hexdigest(), issues=errors, parameter_checks=rows)
        if action_hash is not None:
            report["action_digest"] = action_hash
''')
change('''        report = dict(schema=SCOPE, passed=False, checked_at=time.time(),
''',
       '''        report = dict(schema=scope, passed=False, checked_at=time.time(),
''')
path.write_text(text, encoding="utf-8")
