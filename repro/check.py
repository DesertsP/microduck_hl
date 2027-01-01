"""Small end-to-end checks. No official results are written or replaced."""
import argparse
import json
import sys
from pathlib import Path

from . import sync
from .__main__ import archived, evaluate
from .native import Runtime


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--extended", action="store_true", help="Include endurance trials")
    ap.add_argument("--exact", action="store_true", help="Require identical physics bytes")
    ap.add_argument("--model", type=Path, help="Also check both velstand profiles")
    args = ap.parse_args()
    if sync.OUT.read_bytes() != sync.generate().encode("utf8"):
        raise RuntimeError("Portable adapter is out of sync")
    rt = Runtime(args.model)
    if args.model is None and "onnxruntime" in sys.modules:
        raise RuntimeError("Unrequested model runtime imported")
    examples = ["r000000", "r001024", "r002048", "r004852", "r008704", "r017152"]
    if args.extended:
        examples += ["r003072", "r004096", "r005120", "r006144", "r004806"]
    cases = {r["id"]: r for r in json.loads(archived("design.json"))["cases"]}
    rows = {key: evaluate(rt, cases[key]) for key in examples}
    repeat = evaluate(rt, cases[examples[0]])
    if repeat != rows[examples[0]]:
        raise RuntimeError("Repeated episode changed after reset")
    # Read expected observations only after all control decisions are finished.
    from .__main__ import references
    expected = references(examples, rt.policies)
    exact = ok = count = 0
    for key, sample in rows.items():
        for name, row in sample.items():
            ref = expected[key, name]
            same = ref["trajectory"] == row["trajectory"]
            verdict = all(ref[k] == row[k] for k in ("success", "hard", "errors"))
            print(key, name, row["ticks"], "pass" if row["success"] else "fail",
                  "exact" if same else "different trajectory",
                  "verdict OK" if verdict else "different verdict", flush=True)
            exact += same
            ok += verdict
            count += 1
    print(f"Matching verdicts {ok}/{count}, exact trajectories {exact}/{count}")
    if not rows["r000000"]["code"]["success"] or "fall" not in rows["r004852"]["code"]["hard"]:
        return 1
    return int(args.exact and (exact != count or ok != count))


if __name__ == "__main__":
    raise SystemExit(main())
