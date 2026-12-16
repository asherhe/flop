"""Run from repository root with a fresh destination directory."""
import re
import subprocess
import sys
from pathlib import Path

out = Path(sys.argv[1])
out.mkdir()
revision = "d721c96"
paths = subprocess.check_output(
    ["git", "ls-tree", "-r", "--name-only", revision, "assets"], text=True
).splitlines()
for path in paths:
    if not path.endswith(".yaml") or path.startswith(("assets/spacecraft/", "assets/materials/")):
        continue
    data = subprocess.check_output(["git", "show", f"{revision}:{path}"], text=True)
    if path.startswith("assets/parts/"):
        # Headless loaders validate sprite references. Omit the optional texture overrides.
        data = re.sub(r"^      resources:\n(?:        .*\n)+", "", data, flags=re.M)
    dest = out / Path(path).relative_to("assets")
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(data, encoding="utf-8", newline="\n")
