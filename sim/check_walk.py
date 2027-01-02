"""End-to-end walk, endurance, and optional ONNX baseline regression checks."""

import argparse
import sys
from pathlib import Path

from .__main__ import _load_bundle, evaluate, references
from .session import Night01Session


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--extended", action="store_true", help="Include endurance trials (11 cases)")
    ap.add_argument("--exact", action="store_true", help="Require identical physics bytes")
    ap.add_argument("--model", type=Path, help="Also check both velstand ONNX profiles")
    args = ap.parse_args()
    session = Night01Session(args.model)
    if args.model is None and "onnxruntime" in sys.modules:
        raise RuntimeError("Unrequested model runtime imported")
    examples = ["r000000", "r001024", "r002048", "r004852", "r008704", "r017152"]
    if args.extended:
        examples += ["r003072", "r004096", "r005120", "r006144", "r004806"]
    cases = _load_bundle()["cases"]
    rows = {key: evaluate(session, cases[key]) for key in examples}
    repeat = evaluate(session, cases[examples[0]])
    if repeat != rows[examples[0]]:
        raise RuntimeError("Repeated episode changed after reset")
    expected = references(examples, session.policies)
    exact = ok = count = 0
    for key, sample in rows.items():
        for name, row in sample.items():
            ref = expected[key, name]
            same = ref["trajectory"] == row["trajectory"]
            verdict = all(ref[k] == row[k] for k in ("success", "hard", "errors"))
            print(
                key,
                name,
                row["ticks"],
                "pass" if row["success"] else "fail",
                "exact" if same else "different trajectory",
                "verdict OK" if verdict else "different verdict",
                flush=True,
            )
            exact += same
            ok += verdict
            count += 1
    print(f"Matching verdicts {ok}/{count}, exact trajectories {exact}/{count}")
    if not rows["r000000"]["code"]["success"] or "fall" not in rows["r004852"]["code"]["hard"]:
        return 1
    return int(ok != count or (args.exact and exact != count))


if __name__ == "__main__":
    raise SystemExit(main())
