"""Receipt for new offline runs. Legacy experiments do not have contemporaneous receipts."""

import datetime
import hashlib
import json
import subprocess
import sys
from pathlib import Path


def now():
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


def git(*argv):
    return subprocess.check_output(["git", *argv], text=True).strip()


def run():
    _, module, key, *args = sys.argv
    if (
        not module.isidentifier()
        or not key.replace("-", "_").isidentifier()
        or "vault" in key
    ):
        raise ValueError("module / key")
    root = Path("experiment01/receipts")
    root.mkdir(exist_ok=True)
    dig = hashlib.sha256()
    for f in sorted(Path("experiment01").iterdir()):
        if f.suffix in [".py", ".c", ".h"]:
            dig.update(
                f.name.encode() + b"\0" + hashlib.sha256(f.read_bytes()).digest()
            )
    data = {
        "time": now(),
        "command": " ".join([module, key, *args]),
        "branch": git("branch", "--show-current"),
        "commit": git("rev-parse", "HEAD"),
        "source_sha256": dig.hexdigest(),
        "uncommitted": git(
            "status", "--porcelain", "--", "experiment01/*.py", "experiment01/*.h", "experiment01/*.c"
        ),
    }

    def save(tag, d):
        with (root / f"{key}.{tag}.json").open("x", encoding="utf8") as f:
            json.dump(d, f, ensure_ascii=False, indent=1)
            f.write("\n")

    save("start", data)
    status = "exception"
    try:
        subprocess.run([sys.executable,"-m","experiment01."+module,key,*args],check=True)
        status = "complete"
    finally:
        save("end", {"time": now(), "status": status})


if __name__ == "__main__":
    run()
