"""Re-audit the recorded pairs, including controller identity and trial order."""
import gzip
import hashlib
import json
from collections import Counter
from rr.run import audit, check_row, HERE, schedule
from rr.controller import walk, source


def verify():
    folder = HERE / "evidence" / "holdout"
    meta = json.loads((folder / "design.json").read_bytes())
    config = json.loads((HERE / "config.json").read_bytes())
    assert meta["config"] == config
    for name, fn, key in (("walk", lambda: walk(*config["walk"]), "walk"),
                          ("seat", lambda: source(config["rise"]), "seat")):
        assert hashlib.sha256(fn().encode()).hexdigest() == meta["sha256"][key], name
    with gzip.open(folder / "pairs.jsonl.gz") as f:
        rows = list(map(json.loads, f))
    assert meta["cases"] == [c for c, _ in rows]
    changes = Counter()
    for (case, pair), expected in zip(rows, schedule(9740000, 32), strict=True):
        assert tuple(case) == expected
        for actor, row in zip(("code", "candidate"), pair, strict=True):
            check_row(case, actor, row)
        a, b = pair
        if a["success"] != b["success"]:
            changes[case[0], case[2], b["success"]] += 1
    result = audit(rows)
    assert result == json.loads((folder / "summary.json").read_bytes())
    print("Verified", len(rows), "pairs", changes, result["veto"])


if __name__ == "__main__":
    verify()
