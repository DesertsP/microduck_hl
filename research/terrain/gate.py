"""Audit a completed T01 batch offline. Exit 0 = equality on the sampled
wood proxy only, 1 = veto, 2 = invalid evidence. No policy or model is run.

    python -m terrain.gate runs/terrain/validation [other/batch ...]

Checks local consistency against the supplied design and completion record.
The records are not signatures. This check cannot authorize hardware use.
"""
import argparse
from collections import Counter, defaultdict
import gzip
import hashlib
import json
import math
from pathlib import Path
import re
import zlib


KEY = ("seed", "task", "kind", "stress")
CONDITIONS = ("family", "imu", "lag", "surface")
LOWER = ("tilt", "slip_mm", "stop_mm", "onset", "vx_err", "vy_err", "turn_err",
         "power_proxy", "jump")
STRAIGHT = ("peak_y", "drift_mm", "yaw")
OPTIONAL = {"stop_mm", "onset", "vx_err", "vy_err", "turn_err"}
SCORED = LOWER + STRAIGHT + ("success", "fall", "hard", "errors", "first10",
                            "ticks", "dx", "steps", "advanced30", "drops")


def require(ok, why):
    if not ok:
        raise ValueError(why)


def unique(items):
    obj = dict(items)
    require(len(obj) == len(items), "duplicate JSON key")
    return obj


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def validate(row, key):
    require(re.fullmatch("[0-9a-f]{64}", row["trajectory"]), f"{key}: bad trajectory hash")
    require(row["family"] == row["seed"] % 4 and number(row["lag"]) and number(row["imu"])
            and isinstance(row["surface"], list) and row["surface"] and all(map(number, row["surface"])),
            f"{key}: invalid conditions")
    for field in ("hard", "errors"):
        flags = row[field]
        require(isinstance(flags, list) and all(isinstance(s, str) and s for s in flags)
                and len(set(flags)) == len(flags), f"{key}: invalid {field}")
    require(row["fall"] is ("fall" in row["hard"]) and
            row["success"] is (not (row["hard"] or row["errors"])), f"{key}: inconsistent score")
    for field in LOWER + STRAIGHT + ("dx",):
        v = row[field]
        require((field in OPTIONAL and v is None) or number(v), f"{key}: invalid {field}")
    for field in ("ticks", "steps", "trigger", "drops"):
        require(type(row[field]) is int and row[field] >= 0, f"{key}: invalid {field}")
    t = row["first10"]
    require(row["ticks"] > 0 and (t is None or type(t) is int and 0 <= t < row["ticks"])
            and (t is not None) == (row["tilt"] >= 10), f"{key}: inconsistent first10")
    require(type(row["advanced30"]) is (bool if row["task"].startswith("long") else type(None)),
            f"{key}: invalid advanced30")


def load(path):
    """Require the complete case × actor product, including non-wood controls."""
    design = json.loads((path / "design.json").read_bytes(), object_pairs_hook=unique)
    end = json.loads((path / "complete.json").read_bytes(), object_pairs_hook=unique)
    variants = design["variants"]
    names = [a for a, v in variants.items() if v is not None]
    require(len(names) == 1 and names[0] not in {"code", "export", "execution"}
            and variants["code"] is None, "expected code and one candidate")
    name = names[0]
    params = variants[name]
    require(isinstance(params, list) and params and all(map(number, params)), "invalid candidate")
    require(set(variants) == ({"code", name} | ({"export", "execution"} if design["reference"] else set())),
            "unexpected reference actors")
    cases = set()
    for c in design["cases"]:
        require(isinstance(c, list) and len(c) == 4 and type(c[0]) is int
                and all(isinstance(s, str) and s for s in c[1:]), "invalid design case")
        require(tuple(c) not in cases, f"duplicate case {c}")
        cases.add(tuple(c))
    require(any(k[2] == "wood" for k in cases), "no wood cases")
    plain, zipped = path / "stats.jsonl", path / "stats.jsonl.gz"
    require(plain.is_file() != zipped.is_file(), "expected exactly one stats file")
    digest, totals, by_case = hashlib.sha256(), Counter(), defaultdict(dict)
    with (plain.open("rb") if plain.is_file() else gzip.open(zipped, "rb")) as f:
        for line in f:
            digest.update(line)  # keep CRLF intact in Windows archives
            row = json.loads(line, object_pairs_hook=unique)
            key = tuple(row[k] for k in KEY)
            actor = row["actor"]
            require(type(key[0]) is int and key in cases and actor in variants, f"unexpected {key}/{actor}")
            require(actor not in by_case[key], f"duplicate row {key}/{actor}")
            validate(row, key)
            by_case[key][actor] = row
            totals.update({actor+"/n": 1, actor+"/pass": int(row["success"]), actor+"/fall": int(row["fall"])})
    require(digest.hexdigest() == end["sha256"], "stats SHA-256 mismatch")
    require(dict(totals) == end["totals"], "completion counts mismatch")
    for key in cases:
        group = by_case[key]
        require(group.keys() == variants.keys(), f"incomplete {key}")
        require(all(r[k] == group["code"][k] for r in group.values() for k in CONDITIONS),
                f"unpaired conditions {key}")
        if "panel.py" in design["source"] and design["args"][1:2] in (["forward"],["reverse"],["stresses"]):
            require(all(r[k] == group["code"][k] for r in group.values() for k in ("total_mass","weak")),
                    f"unpaired motor or payload {key}")
    return design, name, by_case, end["sha256"]


def compare(a, b):
    """No tolerances. Changes in signed displacement alone are not command errors."""
    worse = {}
    fields = LOWER + (STRAIGHT if a["task"].startswith(("short", "long")) else ())
    for field in fields:
        old, new = a[field], b[field]
        if old is not None and (new is None or abs(new) > abs(old)):
            worse[field] = [old, new]
    if a["advanced30"] and not b["advanced30"]:
        worse["advanced30"] = [True, False]
    if a["first10"] is not None and b["first10"] is not None and b["first10"] < a["first10"]:
        worse["first10"] = [a["first10"], b["first10"]]
    return dict(worse=worse, new_hard_flags=sorted(set(b["hard"]) - set(a["hard"])),
                new_errors=sorted(set(b["errors"]) - set(a["errors"])),
                changed_fields={k: [a[k], b[k]] for k in SCORED if a[k] != b[k]})


def audit(path):
    design, name, groups, digest = load(Path(path))
    total = Counter()
    stress, families, changes = defaultdict(Counter), defaultdict(Counter), []
    for key, g in sorted(groups.items()):
        if key[2] != "wood":
            continue
        a, b = g["code"], g[name]
        same = a["trajectory"] == b["trajectory"]
        require(not same or all(a[k] == b[k] for k in SCORED), f"same trace, inconsistent metrics {key}")
        obs = dict(n=1, equal=int(same), triggered=int(b["trigger"] > 0),
                   code_pass=int(a["success"]), candidate_pass=int(b["success"]),
                   code_falls=int(a["fall"]), candidate_falls=int(b["fall"]),
                   code_hard=int(bool(a["hard"])), candidate_hard=int(bool(b["hard"])),
                   lost_pass=int(a["success"] and not b["success"]),
                   new_fall=int(b["fall"] and not a["fall"]),
                   new_hard=int(bool(b["hard"]) and not a["hard"]),
                   new_tilt10=int(a["first10"] is None and b["first10"] is not None),
                   changed_pass=int(a["success"] and not same))
        for counter in (total, stress[key[3]], families[a["family"]]):
            counter.update(obs)
        if not same:
            changes.append(dict(case=key, originally_passed=a["success"], trigger=b["trigger"],
                                **compare(a, b)))
    if name.startswith("rev_"):
        hashes={g[name]["reverse_sha256"] for g in groups.values()}
        require(len(hashes)==1 and re.fullmatch("[a-f0-9]{64}",next(iter(hashes))), "reverse source mismatch")
        ctrl_hash=next(iter(hashes))
    elif re.fullmatch(r"f\d\d",name):
        ctrl_hash=hashlib.sha256((design['source']['feedback.c']+design['source']['feedback.h']).encode()).hexdigest()
    else:
        ctrl_hash=design["source"].get("response.c") or design["source"]["adaptive.c"]
    return dict(batch=design["batch"], sha256=digest, candidate=name, params=design["variants"][name],
                adaptive_sha256=ctrl_hash,
                wood_equal=not changes, counts=total,
                by_stress=stress, by_family=families, changes=changes)


def check(paths):
    reports = [audit(p) for p in paths]
    require(reports and len({r["sha256"] for r in reports}) == len(reports), "empty or repeated batch")
    require(all(r[k] == reports[0][k] for r in reports for k in ("candidate", "params", "adaptive_sha256")),
            "different candidates across batches")
    return dict(wood_equal=all(r["wood_equal"] for r in reports), batches=reports)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+")
    try:
        result = check(parser.parse_args().paths)
    except (OSError, ValueError, KeyError, TypeError, OverflowError, EOFError, zlib.error) as exc:
        print(json.dumps(dict(wood_equal=False, invalid_evidence=str(exc))))
        raise SystemExit(2)
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result["wood_equal"] else 1)
