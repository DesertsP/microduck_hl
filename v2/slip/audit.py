"""Rebuild the diagnostic tables from verified caches without running physics."""

from argparse import ArgumentParser
from collections import Counter
import csv
import gzip
from io import StringIO, BytesIO
import json
from pathlib import Path
import numpy as np

from .source import HERE, ROOT, RUNS, ACTORS, KEY, choose, load, pre, require, sha, tag
from .events import first, one, paths
from .replay import cached, read
from .proxy import proxy, static_test


def screen_rules(rows):
    filters = {
        "any": lambda r: True, "radius": lambda r: r["radius"] > .105,
        "pitch_rate": lambda r: abs(r["pitch_rate"]) > 1.1,
        "gyro": lambda r: r["omega"] >= 3,
        "leg_error": lambda r: r["leg_err"] >= 1.30,
        "joint": lambda r: r["omega"] >= 3 and r["leg_err"] >= 1.30,
        "velocity": lambda r: r["leg_vel"] >= 10,
        "either": lambda r: r["omega"] >= 2.4 or r["leg_err"] >= 1.30,
    }
    for actor in ACTORS.values():
        for phase in ("stop", "drive"):
            cohort = [r for r in rows if r["actor"] == actor and (r["age"] >= 0) == (phase == "stop")]
            if not cohort:
                continue
            for name, test in filters.items():
                hits = [r for r in cohort if test(r)]
                yield dict(actor=actor, phase=phase, rule=name, n=len(cohort), flagged=len(hits),
                           **{k: sum(int(r[k]) for r in hits) for k in
                              ("new_slide", "saved", "complete", "new_fall", "passed", "base_pass")})


def alarms(r, b):
    """Evaluate causal signals continuously, then label relative to an event offline."""
    y, aux = read(cached(b), b)
    f = r["first"]
    o = np.column_stack((y[:, 16:50], np.vstack((np.zeros(14), y[:-1, 50:64]))))
    h = proxy(o)
    speed, height, slope, error, code = h.T
    joints = [0, 1, 2, 3, 4, 9, 10, 11, 12, 13]
    residual = np.linalg.norm((o[:, 34:48] - o[:, 6:20])[:, joints], axis=1)
    rate = np.linalg.norm(o[:, :3], axis=1)
    high = rate >= 3
    rules = {
        "speed": speed >= .75, "gyro": high, "leg_error": residual >= 1.3, "foot_error": error >= .10,
        "A": high & (error >= .10), "B": (rate >= 2.4) & (error >= .09) & (abs(height) >= .010),
        "C": high & (abs(height) >= .012) & (error >= .10),
        "D": high & (speed >= .65), "foot": high & (speed >= .65) & (error >= .10),
        "F": high & (error >= .12) & (abs(height) >= .015),
        "G": (rate >= 4.) & (error >= .12) & (abs(height) >= .015),
        "joint": high & (residual >= 1.3),
    }
    require(np.array_equal(rules["joint"], (code.astype(int) & 1) > 0), "joint warning")
    require(np.array_equal(rules["foot"], (code.astype(int) & 2) > 0), "proxy warning")
    t = np.arange(len(y))
    intervals = {"all": t >= f, "stop": (t >= f) & (y[:, 94] == 0), "active": aux[:, 3] > 0}
    labels = dict(batch=r["batch"], actor=b["actor"], case=tag(b), group=r["group"], seed=b["seed"],
                  first=f, decision_phase=r["decision_phase"], new_slide=r["new_slide"])
    warnings, timeline = [], []
    for scope, permitted in intervals.items():
        for name, mask in rules.items():
            on = permitted & mask
            near = on & (t >= r["load_start"] - 5) & (t <= r["load_start"] - 2)
            ahead = on & (t <= r["focus"] - 2)
            correct = near & ((height > 0) == (r["foot"] == "L"))
            warnings.append(dict(labels, scope=scope, rule=name, available=int(permitted.sum()),
                                fired=int(on.sum()), at=first(on), ahead=first(ahead),
                                near=first(near), side_aligned=first(correct)))
    for i in range(f, len(y)):
        timeline.append(dict(case=tag(b), actor=b["actor"], t=i, zero=y[i, 94] == 0,
                             active=aux[i, 3] > 0, omega=rate[i], leg_err=residual[i],
                             speed=speed[i], height=height[i], slope=slope[i], foot_err=error[i], bits=int(code[i])))
    landings = []
    p = paths(y)
    for j in range(2):
        loaded = y[:, 7+j] > .2
        for start in np.flatnonzero(loaded & np.r_[False, ~loaded[:-1]] & (t >= f + 2)):
            end = first(~loaded & (t > start))
            end = len(y) if end is None else end
            rng = slice(max(f, start-5), start-1)
            landings.append(dict(labels, start=start, side="LR"[j], end_exclusive=end,
                                 after_stop=y[start, 94] == 0, clear=y[start-1, 9+j] == 0,
                                 first_N=y[start, 7+j], first_mm=p[start, j]*1000,
                                 peak_mm=p[start:end, j].max()*1000, omega=rate[rng].max(),
                                 leg_error=residual[rng].max(), speed=speed[rng].max(), error=error[rng].max(),
                                 height=np.max(abs(height[rng])), joint=rules["joint"][rng].any(),
                                 foot=rules["foot"][rng].any()))
    return warnings, timeline, landings


def rollup(records):
    layers = {
        "new_g22": lambda r: r["actor"] == "g22" and r["new_slide"],
        "new_g22_stop": lambda r: r["actor"] == "g22" and r["new_slide"] and r["decision_phase"] == "stop",
        "new_g22_earlyIDs": lambda r: r["actor"] == "g22" and r["new_slide"] and r["seed"] < 9640192,
        "new_g22_lateIDs": lambda r: r["actor"] == "g22" and r["new_slide"] and r["seed"] >= 9640192,
        "full_g22": lambda r: r["actor"] == "g22" and r["group"] == "full_rescue",
        "full_g22_stop": lambda r: r["actor"] == "g22" and r["group"] == "full_rescue" and r["decision_phase"] == "stop",
        "partial_g22": lambda r: r["actor"] == "g22" and r["group"] == "partial_rescue",
        "full_r122": lambda r: r["actor"] == "r122" and r["group"] == "full_rescue",
        "gate13": lambda r: r["batch"] == "gate13",
    }
    for name, included in layers.items():
        groups = {}
        for r in records:
            if included(r):
                groups.setdefault((r["scope"], r["rule"]), []).append(r)
        for (scope, rule), rows in groups.items():
            yield dict(layer=name, scope=scope, rule=rule, n=len(rows), machines=len({r["seed"] for r in rows}),
                       available=sum(r["available"] for r in rows), fired=sum(r["fired"] for r in rows),
                       any_alarm=sum(r["at"] is not None for r in rows),
                       before50=sum(r["ahead"] is not None for r in rows) if rows[0]["new_slide"] else None,
                       before_landing=sum(r["near"] is not None for r in rows) if rows[0]["new_slide"] else None,
                       side_correct=sum(r["side_aligned"] is not None for r in rows) if rows[0]["new_slide"] else None)


def table(rows, pack):
    buf = StringIO(newline="")
    writer = csv.DictWriter(buf, list(rows[0]), lineterminator="\n")
    writer.writeheader()
    for row in rows:
        writer.writerow({k: int(v) if isinstance(v, (bool, np.bool_)) else
                         format(v, ".10g") if isinstance(v, (float, np.floating)) else v for k, v in row.items()})
    data = buf.getvalue().encode("utf8")
    if not pack:
        return data
    out = BytesIO()
    with gzip.GzipFile(filename="", mode="wb", fileobj=out, compresslevel=4, mtime=0) as f:
        f.write(data)
    return out.getvalue()


def extract():
    x, screens = load()
    jobs, matches, links = choose(x, screens)
    rows = [pre(a, b, x) for batch in ACTORS for a, b in screens[batch][2]]
    events, frames, warnings, points, landings = [], [], [], [], []
    for batch, a, b, group in jobs:
        entry, detail = one(a, b, group, batch, x)
        events.append(entry)
        frames.extend(detail)
        states, values, loads = alarms(entry, b)
        warnings.extend(states)
        points.extend(values)
        landings.extend(loads)
    reports = {
        "events.csv": events, "windows.csv.gz": frames, "matched.csv": matches, "gate13.csv": links,
        "onsets.csv.gz": rows, "first_gate.csv": list(screen_rules(rows)), "signals.csv.gz": points,
        "landings.csv.gz": landings, "warnings.csv.gz": warnings, "warning_counts.csv": list(rollup(warnings)),
    }
    files = {name: table(rows, name.endswith(".gz")) for name, rows in reports.items()}
    manifest = {
        "cases": len(events), "replay_hashes": len(
            {b["trajectory"] for _, _, b, _ in jobs} | {a["trajectory"] for k, a, _, _ in jobs if k == "gate13"}),
        "static_fk_max_error": static_test().tolist(),
        "baseline_bank": screens["gate13"][0]["banks"],
        "scan": sha((RUNS / "scan/design.json").read_bytes()),
        "sources": {k: dict(controller=d["controller"], design=e["design_sha256"],
                           stats=e["sha256"], n=e["n"]) for k, (d, e, _) in screens.items()},
        "rows": {k: len(v) for k, v in reports.items()},
        "hashes": {k: sha(data) for k, data in files.items()},
        "proxy": sha((HERE / "proxy.h").read_bytes()),
    }
    files["manifest.json"] = (json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=True) + "\n").encode()
    return files, manifest


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    require(args.check or not args.out.exists(), "choose a new directory")
    files, manifest = extract()
    if not args.check:
        args.out.mkdir(parents=True, exist_ok=False)
    for name, data in files.items():
        path = args.out / name
        if args.check:
            require(path.read_bytes() == data, f"mismatch: {name}")
        else:
            with path.open("xb") as f:
                f.write(data)
    print("tables", manifest["rows"], "hashes", manifest["replay_hashes"])


if __name__ == "__main__":
    main()
