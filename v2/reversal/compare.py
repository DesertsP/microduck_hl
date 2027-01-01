"""Recompute paired contrasts, phase counts and effect intervals from sealed records."""
from argparse import ArgumentParser
from collections import Counter, defaultdict
import gzip
from io import BytesIO
from pathlib import Path

import numpy as np

from .diagnose import FIELDS, HERE, count, detail, diagnostic, encoded, read, require, sections, sha, table


def key(r):
    return tuple(r[f] for f in FIELDS)


def arm(r):
    kind = "hold" if r["hold"] else "med3" if r["median3"] else r["supply"]
    return f"{kind}_i{r['imu']}_e{r['lag']}"


def contrasts(r):
    if r["median3"]:
        yield "median_vs_raw", dict(r, median3=False)
        yield "median_vs_lag", dict(r, median3=False, imu=20)
    elif r["hold"]:
        yield "one_hold", dict(r, hold=False)
    else:
        if r["imu"] == 20:
            yield "imu_only", dict(r, imu=0)
        if r["lag"] == 30:
            yield "execution_only", dict(r, lag=15)
        if r["lag"] == 30 and r["imu"] == 20:
            yield "both_delays", dict(r, lag=15, imu=0)
        if r["supply"] != "native":
            yield "power_" + r["supply"], dict(r, supply="native")
            if r["supply"] == "both":
                yield "sag_on_low", dict(r, supply="low")
                yield "low_on_sag", dict(r, supply="sag")
        if r["task"] == "short30":
            yield "faster", dict(r, task="short14")


def align(r, d):
    row = detail(r, d)
    available = (d["t"] >= 250) & (d["read"] > 0)
    for tag, value in (("sensor_vs_start", "pitch_start"), ("sensor_vs_end", "pitch_end"),
                       ("sensor_vs_fresh", "pitch_unfiltered")):
        diff = abs(d["pitch_sensed"][available] - d[value][available])
        row[tag+"_mae"] = float(diff.mean()) if len(diff) else None
    for cause, anchor in (("rear_vs_truth", "truth_rear_t"), ("rear_vs_10", "first10"),
                          ("rear_to_fall", "fail_t")):
        before, after = row["sensor_rear_t"], row[anchor]
        row[cause] = None if before is None or after is None else (
            after-before if cause == "rear_to_fall" else before-after)
    return row


def contrasts_table(data):
    for b in data.values():
        for label, ref in contrasts(b):
            a = data[key(ref)]
            row = dict(seed=b["seed"], kind=b["kind"], family=b["family"], effect=label,
                       old_task=a["task"], task=b["task"], old_arm=arm(a), arm=arm(b))
            for side, r in (("old_", a), ("", b)):
                for field in ("fall", "success", "pre_fall", "stop_fall", "late10_fall",
                              "sensor_reverse", "sensor_front", "steady", "first10", "fail_t"):
                    row[side+field] = r[field]
            row.update(added_hard=" ".join(sorted(set(b["hard"].split()) - set(a["hard"].split()))),
                       added_errors=" ".join(sorted(set(b["errors"].split()) - set(a["errors"].split()))),
                       identical=a["trajectory"] == b["trajectory"],
                       clamp_change_pp=100*(b["clamped"]/b["substeps"]-a["clamped"]/a["substeps"]))
            yield row


def contrast_summary(rows):
    # Resample each machine and all its terrains jointly. Intervals are exploratory.
    groups = defaultdict(list)
    keys = ("effect", "old_task", "task", "old_arm", "arm")
    for r in rows:
        for kind in ("all", r["kind"]):
            groups[tuple(r[k] for k in keys), kind].append(r)
    weights = np.random.default_rng(48390).multinomial(16, [1/16]*16, size=5000)
    for (label, kind), group in sorted(groups.items()):
        totals = Counter()
        flag = Counter()
        for r in group:
            totals.update(identical=int(r["identical"]), new_hard=int(bool(r["added_hard"])))
            flag.update(r["added_hard"].split())
            for metric in ("fall", "success", "pre_fall", "stop_fall", "late10_fall", "steady",
                           "sensor_front", "sensor_reverse"):
                a, b = r["old_"+metric], r[metric]
                totals.update({"old_"+metric: int(a), metric: int(b), "new_"+metric: int(b and not a),
                               "removed_"+metric: int(a and not b)})
        by_machine = defaultdict(list)
        for r in group:
            by_machine[r["seed"]].append(int(r["fall"])-int(r["old_fall"]))
        size = 3 if kind == "all" else 1
        require(len(by_machine) == 16 and all(len(r) == size for r in by_machine.values()), "missing machine")
        diff = np.array([sum(by_machine[k]) for k in sorted(by_machine)])
        lo, hi = np.percentile(100*(weights @ diff)/len(group), (2.5, 97.5))
        yield dict(zip(keys, label), kind=kind, n=len(group), **dict(totals), machines=16,
                   machines_new=len({r["seed"] for r in group if r["fall"] and not r["old_fall"]}),
                   machines_avoided=len({r["seed"] for r in group if r["old_fall"] and not r["fall"]}),
                   new_slide=flag["slide"], new_limit=flag["limit"],
                   fall_change_pp=100*diff.sum()/len(group), lo_pp=lo, hi_pp=hi,
                   clamp_change_pp=np.mean([r["clamp_change_pp"] for r in group]))


def families(data):
    groups = defaultdict(list)
    for r in data:
        for fam in (r["family"], "all"):
            groups[r["task"], arm(r), str(fam)].append(r)
    for (task, group, family), members in sorted(groups.items()):
        yield dict(task=task, arm=group, family=family, **count(members))


def compress(raw):
    out = BytesIO()
    with gzip.GzipFile(filename="", mode="wb", fileobj=out, mtime=0, compresslevel=4) as f:
        f.write(raw)
    return out.getvalue()


def build():
    data, end = read()
    detailed = {k: align(*pair) for k, pair in data.items()}
    rows = list(detailed.values())
    comparisons = list(contrasts_table(detailed))
    report = {"detail.csv": rows, "conditions.csv": list(sections(rows)),
              "diagnostic.csv": list(diagnostic(rows)), "families.csv": list(families(rows)),
              "pairs.csv.gz": comparisons, "paired_counts.csv": list(contrast_summary(comparisons))}
    signals = {}
    for name, items in report.items():
        text = table(items)
        signals[name] = compress(text) if name.endswith(".gz") else text
    manifest = dict(input=end, units="paired machine", bootstrap_seed=48390, bootstrap_draws=5000,
                    tables={k: dict(rows=len(report[k]), sha256=sha(v)) for k, v in signals.items()})
    signals["manifest.json"] = encoded(manifest)
    return signals


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    require(args.check or not args.out.exists(), "choose a fresh folder")
    files = build()
    if not args.check:
        args.out.mkdir(parents=True, exist_ok=False)
    for name, raw in files.items():
        dest = args.out / name
        if args.check:
            require(dest.read_bytes() == raw, "mismatch " + name)
        else:
            with dest.open("xb") as f:
                f.write(raw)
        print(name, len(raw))
