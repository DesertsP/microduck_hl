"""Check the two selected warnings on unchanged q09 observations. No control or replay."""

from argparse import ArgumentParser
from collections import defaultdict
import json
from pathlib import Path
import numpy as np

from .audit import table
from .source import HERE, RUNS, load, new, require, sha, stop, tag
from .proxy import proxy
from v2.scan import data, sliced


def run():
    episodes, x = data()
    require(len(episodes) == 16800 and all(9610000 <= r["seed"] < 9650000 for r in episodes), "wrong scope")
    rows = []
    for r in episodes:
        s = stop(r)
        observed = max(r["ticks"] - s, 0)
        o = sliced(r, x)[s:, :48]
        bits = proxy(o)[:, 4].astype(np.uint8) if observed else np.zeros(0, dtype=np.uint8)
        result = dict(case=tag(r), kind=r["kind"], task=r["task"], seed=r["seed"], passed=r["success"],
                      fell=r["fall"], slide="slide" in r["hard"], stop_ticks=observed)
        for bit, name in ((1, "joint"), (2, "foot")):
            triggers = np.flatnonzero(bits & bit)
            result[name] = len(triggers)
            result["first_" + name] = int(triggers[0] + s) if len(triggers) else None
        rows.append(result)
    groups = defaultdict(list)
    for r in rows:
        for kind in ("all", r["kind"]):
            for task in ("all", r["task"]):
                groups[kind, task].append(r)
    for_table = []
    for (kind, task), group in groups.items():
        for mode, keep in (("all", lambda r: True), ("success", lambda r: r["passed"]),
                           ("slide", lambda r: r["slide"]), ("fall", lambda r: r["fell"])):
            items = [r for r in group if keep(r)]
            row = dict(kind=kind, task=task, outcome=mode, n=len(items),
                       exposed=sum(r["stop_ticks"] > 0 for r in items),
                       frames=sum(r["stop_ticks"] for r in items))
            for name in ("joint", "foot"):
                row[name+"_episodes"] = sum(r[name] > 0 for r in items)
                row[name+"_frames"] = sum(r[name] for r in items)
            for_table.append(row)
    return rows, for_table


def contrasts():
    _, screens = load()
    rows = screens["gate13"][2]
    keys = {tag(a) for a, b in rows if new(a, b)}
    for a, b in sorted(rows, key=lambda pair: (tag(pair[0]), pair[1]["actor"])):
        if tag(a) in keys:
            yield dict(case=tag(a), actor=b["actor"], first=b["first_trigger"],
                       base_slip=a["slip_mm"], slip=b["slip_mm"], new_slide=new(a, b),
                       base_fall=a["fall"], fall=b["fall"], passed=b["success"],
                       errors=" ".join(b["errors"]), hard=" ".join(b["hard"]),
                       trajectory=b["trajectory"])


if __name__ == "__main__":
    p = ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--check", action="store_true")
    args = p.parse_args()
    require(args.check or not args.out.exists(), "new folder required")
    rows, groups = run()
    comparisons = list(contrasts())
    files = {"q09.csv.gz": table(rows, True), "groups.csv": table(groups, False),
             "gate13_controls.csv": table(comparisons, False)}
    manifest = {"inputs": {name: sha((RUNS / name).read_bytes()) for name in
                           ("scan/design.json", "gate13/complete.json")},
                "proxy": sha((HERE / "proxy.h").read_bytes()),
                "output": {k: sha(v) for k, v in files.items()}}
    files["manifest.json"] = (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode()
    if not args.check:
        args.out.mkdir(parents=True, exist_ok=False)
    for name, raw in files.items():
        dest = args.out / name
        if args.check:
            require(dest.read_bytes() == raw, name)
        else:
            with dest.open("xb") as f:
                f.write(raw)
    for r in groups:
        if r["kind"] in ("wood", "mat", "all") and r["task"] == "all":
            print(r)
