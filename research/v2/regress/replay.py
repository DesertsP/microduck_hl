"""Audit and replay selected *development* pairs by case number."""
import argparse
from pathlib import Path
import re

import numpy as np

from .audit import load, records, require, sha, verify
from .harness import OUT, Harness, bridge_source, q09_monitor
from .run import hashes


def replay(folder, indices, source=None, save=None):
    verify(folder)
    design = load((folder / "design.json").read_bytes())
    require(design["stage"] == "development", "no new rollouts on the holdout")
    require(design["source"] == hashes(), "restore the exact evaluator before replay")
    require(design["bridge"] == sha(bridge_source().encode()), "host changed")
    require(indices and min(indices) >= 0 and max(indices) < len(design["cases"]), "case range")
    if design["monitor"]:
        candidate = q09_monitor()
    else:
        require(source is not None, "supply your trusted original --source")
        candidate = source.read_text(encoding="utf8")
    require(design["controller"] == sha(candidate.encode()), "different candidate")
    harness = Harness(candidate, design["knobs"])
    if save:
        require(re.fullmatch(r"[a-zA-Z0-9_-]+", save), "bad output folder")
        (OUT / save).mkdir(exist_ok=False)
    for i, case, rows, _ in records(folder, design):
        if i not in indices:
            continue
        arrays = {}
        for expected in rows:
            actor = expected["actor"]
            actual, trace = harness.run(case, actor)
            require(actual == expected, f"replay mismatch at {i}/{actor}")
            arrays[actor] = trace
        print(i, case, [r["trajectory"] for r in rows])
        if save:
            with (OUT / save / f"{i}.npz").open("xb") as f:
                np.savez_compressed(f, **arrays)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("indices", type=int, nargs="+")
    parser.add_argument("--source", type=Path)
    parser.add_argument("--save", help="save verified 96-column arrays to a new local output folder")
    args = parser.parse_args()
    replay(args.folder, args.indices, args.source, args.save)
