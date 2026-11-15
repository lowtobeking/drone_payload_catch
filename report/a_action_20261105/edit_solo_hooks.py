from pathlib import Path

path = Path("payload_catch/solo_validation_node.py")
text = path.read_text(encoding="utf-8")

def change(old, new):
    global text
    if text.count(old) != 1:
        raise RuntimeError("expected one match: " + old[:80])
    text = text.replace(old, new, 1)

change(
    '''class SoloNode(Node):
    def __init__(self, role, *, test_context=None):
        super().__init__("a_solo_"+role)
''',
    '''class SoloNode(Node):
    scope = SCOPE
    topic = TOPIC
    control = CONTROL
    node_prefix = "a_solo_"
    start_confirm = "A_ONLY_TAKEOFF"
    log_prefix = "A_SOLO "

    def configure_extra(self, param):
        pass

    def code_fingerprint(self):
        return code_digest(self.root)

    def make_core(self, role):
        return SoloSupervisor(self.cfg, execute=self.execute) if role == "supervisor" else SoloMission(self.cfg)

    def message_tags(self):
        return {}

    def __init__(self, role, *, test_context=None):
        super().__init__(self.node_prefix+role)
''')
change(
    '''        self.cfg = load_config(param("config"))
        self.execute = param("execute")
        self.root = Path(param("source_root")).resolve()
''',
    '''        self.cfg = load_config(param("config"))
        self.execute = param("execute")
        self.root = Path(param("source_root")).resolve()
        self.configure_extra(param)
''')
change("        self.fingerprint = code_digest(self.root)\n",
       "        self.fingerprint = self.code_fingerprint()\n")
change('''        self.core = SoloSupervisor(self.cfg, execute=self.execute) if role == "supervisor" else SoloMission(self.cfg)
''', '''        self.core = self.make_core(role)
''')
start = text.index("class SoloNode(Node):")
end = text.index("\ndef main():", start)
block = text[start:end]
block = block.replace("TOPIC+", "self.topic+")
block = block.replace("== SCOPE", "== self.scope")
block = block.replace("scope=SCOPE", "scope=self.scope")
block = block.replace("CONTROL.items()", "self.control.items()")
block = block.replace('"A_ONLY_TAKEOFF"', "self.start_confirm")
block = block.replace('"A_SOLO "+phase', "self.log_prefix+phase")
block = block.replace("data.update(config_digest=self.cfg.digest, code_digest=self.fingerprint)",
                      "data.update(config_digest=self.cfg.digest, code_digest=self.fingerprint, **self.message_tags())")
block = block.replace("config_digest=self.cfg.digest, code_digest=self.fingerprint,\n",
                      "config_digest=self.cfg.digest, code_digest=self.fingerprint,\n            **self.message_tags(),\n")
# The base constructor retains the default start phrase as a class attribute.
block = block.replace("    start_confirm = self.start_confirm", '    start_confirm = "A_ONLY_TAKEOFF"')
text = text[:start] + block + text[end:]
path.write_text(text, encoding="utf-8")
