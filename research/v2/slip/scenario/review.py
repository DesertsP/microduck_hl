"""Post-hoc slip bands for six named development screens only.

python -B -m v2.slip.scenario.review
By default, verify both saved outputs. No simulation or control code runs.
"""
import argparse
from bisect import bisect_left
from collections import Counter
import csv
import gzip
import hashlib
from io import StringIO
from itertools import product
import json
import math
from pathlib import Path

from terrain import gate
from v2 import check
from v2.check import require, digest

HERE = Path(__file__).resolve().parent
V2 = HERE.parents[1]
BANK = "bank_cross"
BATCHES = ("cross48_B50X", "cross48_U08X", "cross48_S29X",
           "cross59_U08T", "cross59_S29T", "cross63_S29H")
THRESHOLDS = (30, 50, 80, 100)
GROUND = "wood mat enter exit split splitR patch".split()
TASKS = "short14 short20 short30 turnL turnR".split()


def band(x):
    require(type(x) in (int, float) and math.isfinite(x) and x >= 0, "invalid slip")
    return bisect_left(THRESHOLDS, x)


def crossed(r):
    return bool(r["success"] and r["ordered"] and r["after_steps"] > 0 and r["ended_across"])


def rescore(r):
    """Drop only the slide veto in (50,100]. Preserve every other reason."""
    grade = band(r["slip_mm"])
    require(("slide" in r["hard"]) == (grade >= 2), "unexpected old slide rule")
    require(r["refused"] == ("invalid" in r["hard"]), "refusal")
    boundary = r["kind"] in ("enter", "exit")
    if boundary:
        require(r["cross_complete"] == crossed(r), "old crossing mismatch")
    if grade not in (2, 3):
        return r
    s = dict(r, hard=[reason for reason in r["hard"] if reason != "slide"])
    s["success"] = not (s["hard"] or s["errors"] or s["refused"] or s["fall"])
    if boundary:
        s["cross_complete"] = crossed(s)
    if s["success"]:
        # These checks validate the saved aggregates, not the full contact trace.
        straight = r["task"].startswith("short")
        require(r["ticks"] == (350 if straight else 410) and r["steps"] >= 4
                and 0 <= r["stop_mm"] <= 50, "incomplete movement")
        if straight:
            require(r["dx"] >= .4 * int(r["task"][-2:]) * .04, "short progress")
    return s


def manifest():
    # Only the historical bank plus six predeclared development rows.
    with (V2 / "EXPERIMENT_REGISTRY.csv").open(encoding="utf8", newline="") as f:
        selected = [next(f)] + [line for line in f if line.split(",", 1)[0] in (BANK, *BATCHES)]
    rows = list(csv.DictReader(selected))
    require(len(rows) == 7 and {r["batch"] for r in rows} == {BANK, *BATCHES}, "registry")
    meta = {}
    for row in rows:
        name = row["batch"]
        path = V2 / "evidence" / name
        design = (path / "design.json").read_bytes()
        done = (path / "complete.json").read_bytes()
        d, e = (json.loads(raw, object_pairs_hook=gate.unique) for raw in (design, done))
        require(digest(design) == row["design_sha256"] == e["design_sha256"]
                and digest(done) == row["complete_sha256"] and e["sha256"] == row["sha256"]
                and row["git_at_manifest"] == d["version"] and d["batch"] == name
                and int(row["cases"]) == 13440 and not d["extended"], name)
        if name == BANK:
            require(d["stage"] == "development" and d["variants"] == {"code": None}
                    and int(row["new_rollouts"]) == 13440, "q09")
            for filename in ("bank.py", "trial.py"):
                require(digest((V2 / filename).read_bytes()) == d["source"][filename], filename)
        else:
            require(d["stage"] == "development_replay" and d["cases"] == 13440
                    and d["driver"] == digest((V2 / "bank.py").read_bytes())
                    and digest((path / "source.c").read_bytes()) == d["controller"]
                    and list(d["variants"]) == [name.split("_")[1]]
                    and int(row["new_rollouts"]) == e["n"], name)
        meta[name] = (path, d, e)
    return meta


def deltas(meta, base, expected):
    path, d, e = meta
    name = next(iter(d["variants"]))
    require(d["banks"] == {BANK: expected["bank"]} and e["sha256"] == expected["stats"], name)
    rows = {}
    total = Counter()
    sha = hashlib.sha256()
    with gzip.open(path / "stats.jsonl.gz", "rb") as stream:
        for line in stream:
            sha.update(line)
            r = json.loads(line, object_pairs_hook=gate.unique)
            key = tuple(r[k] for k in check.KEY)
            require(key in base and key not in rows and r["actor"] == name, str(key))
            gate.validate(r, key)
            b = base[key]
            require(all(r[k] == b[k] for k in gate.CONDITIONS)
                    and r["calls"] == b["calls"] and -1 <= r["replay_at"] < b["calls"]
                    and (r["replay_at"] >= 0 or b["refused"]), str(key))
            if r["trajectory"] == b["trajectory"]:
                require(all(r[k] == b[k] for k in gate.SCORED), "inconsistent grade")
            total.update(check.pair(b, r))
            rows[key] = r
    require(len(rows) == e["n"] and sha.hexdigest() == e["sha256"]
            and dict(total) == e["changes"][name]["all"]
            and all(key in rows for key, b in base.items() if b["refused"]), "replay")
    return rows


def summary(name, original, revised, base, cases):
    counts = Counter()
    straight = []
    switches, stops = [], []
    for key, r in original.items():
        s, b = revised[key], base[key]
        i = band(r["slip_mm"])
        counts[i] += 1
        fresh = b["slip_mm"] <= 50 < r["slip_mm"]
        granted = not r["success"] and s["success"]
        if granted:
            switches.append(r["steps"])
            stops.append(r["stop_mm"])
            if r["task"].startswith("short"):
                straight.append(r["dx"] / (int(r["task"][-2:]) * .04))
        if fresh or granted or i >= 3:
            ref = (key, r["trajectory"])
            detail = dict(seed=r["seed"], task=r["task"], kind=r["kind"],
                          q09_slip_mm=b["slip_mm"], q09_fall=int(b["fall"]),
                          slip_mm=r["slip_mm"], new_above50=int(fresh),
                          pass_by_regrade=int(granted), steps_full=r["steps"],
                          short_dx_m=r["dx"] if r["task"].startswith("short") and r["ticks"] == 350 else "",
                          stop_mm=r["stop_mm"], remaining_hard="|".join(s["hard"]),
                          errors="|".join(s["errors"]), trajectory=r["trajectory"])
            actors, saved = cases.setdefault(ref, ([], detail))
            require(saved == detail, "same trace graded differently")
            actors.append(name)
    return dict(bands=[counts[i] for i in range(5)], passed50=sum(r["success"] for r in original.values()),
                passed100=sum(r["success"] for r in revised.values()), regraded=len(stops),
                straight=len(straight), min_straight_ratio=min(straight), min_full_steps=min(switches),
                max_stop_mm=max(stops), wood_guard=sum(r["success"] and r["kind"] == "wood"
                                                      for r in original.values()))


def audit(base, candidate, name):
    return check.audit({k: {"code": r, name: candidate[k]} for k, r in base.items()}, name)


def build():
    meta = manifest()
    _, groups, e = check.read(meta[BANK][0])
    previous = json.loads((V2 / "cross_audit.json").read_bytes(), object_pairs_hook=gate.unique)
    require(set(groups) == set(product(range(9665300, 9665684), TASKS, GROUND, ["base"]))
            and previous["baseline"] == e["sha256"] and previous["paired"] == len(groups), "grid")
    base = {k: v["code"] for k, v in groups.items()}
    revised = {k: rescore(r) for k, r in base.items()}
    cases = {}
    out = {"bands_mm_upper_inclusive": THRESHOLDS, "bank": e["sha256"],
           "q09": summary("q09", base, revised, base, cases), "runs": {}}
    for batch in BATCHES:
        _, d, end = meta[batch]
        name = next(iter(d["variants"]))
        old = previous["runs"][name]
        require(old["batch"] == batch and old["source"] == d["controller"]
                and old["knobs"] == d["variants"][name] and old["physical"] == end["n"], name)
        delta = deltas(meta[batch], base, dict(bank=e["sha256"], stats=old["sha256"]))
        raw = base | delta
        adjusted = revised | {k: rescore(r) for k, r in delta.items()}
        locked = audit(base, raw, name)
        require(json.loads(json.dumps(locked)) == old["audit"], f"{name} old audit")
        sensitivity = audit(revised, adjusted, name)
        require(all(locked["counts"][k] == sensitivity["counts"][k] for k in
                    ("base_fall", "fall", "new_fall", "new_jump", "protected", "rescued")),
                "non-slide outcomes changed")
        out["runs"][name] = dict(batch=batch, recomputed=len(delta), stats=old["sha256"],
                                 **summary(name, raw, adjusted, base, cases),
                                 old_gate=locked["protected_gates"], old_counts=locked["counts"],
                                 revised_audit=sensitivity)
    detail_rows = [dict(actors="|".join(names), **row) for _, (names, row) in sorted(cases.items())]
    buf = StringIO(newline="")
    writer = csv.DictWriter(buf, fieldnames=list(detail_rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(detail_rows)
    return {"counts.json": (json.dumps(out, ensure_ascii=False, indent=1, allow_nan=False) + "\n").encode(),
            "cases.csv": buf.getvalue().encode()}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--create", action="store_true", help="only if saved outputs do not already exist")
    options = cli.parse_args()
    files = build()
    if options.create:
        require(not any((HERE / f).exists() for f in files), "outputs already exist")
    for filename, data in files.items():
        path = HERE / filename
        if options.create:
            with path.open("xb") as f:
                f.write(data)
        else:
            require(path.read_bytes() == data, f"mismatch {filename}")
        print(filename, digest(data))
