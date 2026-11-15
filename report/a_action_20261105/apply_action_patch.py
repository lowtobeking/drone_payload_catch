from pathlib import Path
import re

root = Path("/home/caolihao/drone_payload_catch")
patch = Path("/mnt/c/Users/caoli/action_mocap.patch").read_text(encoding="utf-8")
changes = []
for section in patch.split("diff --git ")[1:]:
    header, *hunks = re.split(r"(?m)^@@ .*? @@.*\n", section)
    rel = header.splitlines()[0].split(" b/", 1)[1]
    path = root / rel
    original = path.read_text(encoding="utf-8")
    updated = original
    for body in hunks:
        lines = body.splitlines(keepends=True)
        old = "".join(line[1:] for line in lines if line.startswith((" ", "-")))
        new = "".join(line[1:] for line in lines if line.startswith((" ", "+")))
        if old not in updated:
            raise ValueError(f"context absent in {rel}: {old[:80]!r}")
        updated = updated.replace(old, new, 1)
    if updated == original:
        raise ValueError(f"no changes in {rel}")
    changes.append((path, rel, updated))
for path, rel, updated in changes:
    path.write_text(updated, encoding="utf-8", newline="\n")
    print(rel)
