"""Recompute V2 regression decisions from retained records, without simulation."""
import argparse
from collections import Counter, defaultdict
import gzip
import hashlib
import json
import math
from pathlib import Path
import re
import zlib


def sha(data):
    return hashlib.sha256(data).hexdigest()


def dump(obj):
    return (json.dumps(obj, ensure_ascii=False, sort_keys=True, allow_nan=False, separators=(",", ":")) + "\n").encode()


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def unique(items):
    obj = dict(items)
    require(len(items) == len(obj), "duplicate JSON key")
    return obj


def load(data):
    item = json.loads(data, object_pairs_hook=unique)
    dump(item)  # disallow nonfinite values
    return item


def check_row(case, actor, row):
    panel, seed = case[:2]
    if panel == "rise":
        _, _, wait, prior, stress, kind = case
        task = f"wait{wait}" + ("_prior" if prior else "")
        require(row["prior"] == prior and row["wait"] == wait, "seat clock")
    else:
        _, _, task, kind, stress = case
    require([row[k] for k in ("panel", "seed", "task", "kind", "stress", "family", "actor")] ==
            [panel, seed, task, kind, stress, seed % 4, actor], "design mismatch")
    for field in ("hard", "errors", "audit_hard"):
        reasons = row[field]
        require(isinstance(reasons, list) and len(set(reasons)) == len(reasons)
                and all(isinstance(s, str) and s for s in reasons), f"invalid {field}")
    require(row["success"] is (not (row["hard"] or row["errors"])), "score")
    require(row["fall"] is ("fall" in row["hard"]), "fall")
    require(row["refused"] is (("refusal" if panel == "rise" else "invalid") in row["hard"]),
            "refused")
    require(re.fullmatch("[0-9a-f]{64}", row["trajectory"]), "trajectory hash")
    require(0 <= row["trigger"] <= row["ticks"] and row["ticks"] > 0, "trigger count")
    require((row["trigger"] == 0 and row["first_trigger"] == -1) or
            (row["trigger"] > 0 and 0 <= row["first_trigger"] < row["ticks"]), "trigger index")


def pair_summary(rows):
    a, b = rows
    conditions = ("lag", "imu", "surface", "drop_schedule", "vel_lag", "voltage",
                  "drop_coeff", "total_mass", "friction")
    require(all(a[k] == b[k] for k in conditions), "unpaired")
    if a["panel"] == "rise" and not a["prior"]:
        require(a["pre_return_hash"] == b["pre_return_hash"], "unmodified sitstand diverged")
    same = a["trajectory"] == b["trajectory"]
    if same:
        require(all(a[k] == b[k] for k in ("ticks", "hard", "errors", "audit_hard",
                                          "success", "fall", "tilt", "jump", "walk_slip_mm")),
                "same trajectory with inconsistent metrics")
    protected = a["kind"] == "wood" and a["success"]
    hard = sorted(set(b["hard"]) - set(a["hard"]))
    extra = sorted(set(b["audit_hard"]) - set(a["audit_hard"]))
    if b["walk_jump"] > .3900002 and b["walk_jump"] > a["walk_jump"] + 1e-7:
        extra.append("walk_jump")
    veto = hard + extra
    if protected and not same:
        veto.append("wood_changed")
    attr = {
        "pairs": 1, "equal": same, "protected": protected, "protected_equal": protected and same,
        "base_pass": a["success"], "pass": b["success"],
        "gained_pass": not a["success"] and b["success"],
        "lost_pass": a["success"] and not b["success"],
        "base_fall": a["fall"], "fall": b["fall"],
        "new_fall": not a["fall"] and b["fall"], "saved": a["fall"] and not b["fall"],
        "rescued_pass": a["fall"] and b["success"],
        "new_hard": bool(hard), "new_extra": bool(extra),
        "base_hard": bool(a["hard"]), "hard": bool(b["hard"]),
        "base_audit_hard": bool(a["audit_hard"]), "audit_hard": bool(b["audit_hard"]),
        "base_refusal": a["refused"], "refusal": b["refused"],
        "triggered": b["trigger"] > 0, "veto": bool(veto),
        "base_fall_first2": a.get("fall_first2", False), "fall_first2": b.get("fall_first2", False),
        "base_cross_complete": a.get("cross_complete", False),
        "cross_complete": b.get("cross_complete", False),
    }
    return {key: int(value) for key, value in attr.items()}, veto


def records(folder, design):
    digest = hashlib.sha256()
    cases = design["cases"]
    require(cases and len({tuple(c) for c in cases}) == len(cases), "missing or duplicate cases")
    with gzip.open(folder / "stats.jsonl.gz", "rb") as stream:
        for index, case in enumerate(cases):
            rows = []
            for actor in ("code", "candidate"):
                raw = stream.readline()
                require(raw, f"missing record {index}/{actor}")
                row = load(raw)
                check_row(case, actor, row)
                digest.update(raw)
                rows.append(row)
            yield index, case, rows, digest
        require(not stream.readline(), "unexpected trailing records")


def summarize(folder, design):
    groups = defaultdict(Counter)
    vetoes = []
    changed = []
    causes = Counter()
    failures = Counter()
    peaks = {}
    for i, case, rows, digest in records(folder, design):
        a, b = rows
        counts, causes_new = pair_summary(rows)
        panel, kind = a["panel"], a["kind"]
        section = f"{panel}/{kind}"
        keys = (
            "all", f"panel/{panel}", f"surface/{kind}", f"section/{section}",
            f"task/{section}/{a['task']}", f"family/{section}/{a['family']}",
            f"stress/{section}/{a['stress']}",
        )
        for key in keys:
            groups[key].update(counts)
        if causes_new:
            vetoes.append([i, causes_new])
            causes.update(causes_new)
        if not counts["equal"]:
            changed.append(i)
        for r in rows:
            prefix = f"{section}/{r['actor']}/"
            for k in ("hard", "errors", "audit_hard"):
                failures.update(prefix + k + "/" + reason for reason in r[k])
            for metric in ("walk_jump", "walk_slip_mm", "tilt"):
                peaks[prefix + metric] = max(peaks.get(prefix + metric, 0.), r[metric])
    losses = sorted(k[8:] for k, v in groups.items()
                    if k.startswith("section/") and v["pass"] < v["base_pass"])
    crossing = sorted(k[8:] for k, v in groups.items()
                      if k.startswith("section/") and v["cross_complete"] < v["base_cross_complete"])
    if design["monitor"]:
        require(not changed and not groups["all"]["triggered"], "shadow trajectory mismatch")
    summary = dict(
        totals=groups.pop("all"), groups=groups, failures=failures, changed=changed,
        vetoes=vetoes, new_causes=causes, peaks=peaks, completion_declined=losses,
        crossing_declined=crossing, pass_regression=not (vetoes or losses or crossing),
    )
    return summary, digest.hexdigest()


def verify(folder):
    manifest = (folder / "design.json").read_bytes()
    end = load((folder / "complete.json").read_bytes())
    require(sha(manifest) == end["design_sha256"], "manifest digest")
    design = load(manifest)
    require(sha((folder / "source.c").read_bytes()) == design["controller"], "controller digest")
    require(load((folder / "knobs.json").read_bytes()) == design["knobs"], "candidate knobs")
    knobs = design["knobs"]
    require(len(knobs) == 12 and all(type(k) in (float, int) and math.isfinite(k) for k in knobs), "bad knobs")
    summary, digest = summarize(folder, design)
    require(digest == end["sha256"], "statistics digest")
    require(sha((folder / "stats.jsonl.gz").read_bytes()) == end["gzip_sha256"], "gzip digest")
    require(dump(summary) == (folder / "summary.json").read_bytes() and
            sha(dump(summary)) == end["summary_sha256"], "summary mismatch")
    require(end["episodes"] == 2 * len(design["cases"]) == 2 * summary["totals"]["pairs"], "count")
    require(end["pass_regression"] == summary["pass_regression"], "decision")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    try:
        verdict = verify(args.folder)
    except (OSError, KeyError, TypeError, ValueError, EOFError, zlib.error) as exc:
        print("Incomplete evidence:", exc)
        raise SystemExit(2)
    print(json.dumps({k: v for k, v in verdict.items()
                      if k in ("totals", "new_causes", "completion_declined", "crossing_declined",
                               "pass_regression")}, indent=2))
    raise SystemExit(0 if verdict["pass_regression"] else 1)
