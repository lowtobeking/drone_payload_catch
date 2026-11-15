from pathlib import Path
path=Path("payload_catch/solo_validation_node.py")
text=path.read_text(encoding="utf-8")
old="data.update(config_digest=self.cfg.digest, code_digest=self.fingerprint, **self.message_tags())"
new="data.update(scope=self.scope, config_digest=self.cfg.digest, code_digest=self.fingerprint, **self.message_tags())"
assert text.count(old)==1
path.write_text(text.replace(old,new,1),encoding="utf-8")
