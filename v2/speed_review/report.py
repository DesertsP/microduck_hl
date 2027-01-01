"""Rebuild paired speed tables from verified records, never from simulations."""
import os
for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"

import argparse
from collections import Counter, defaultdict
import csv
from functools import lru_cache
import gzip
from io import StringIO
import json
from pathlib import Path

import numpy as np

from v2 import check
from .window import HERE, ARCHIVE, Q09, REQUEST, TURN, digest, require

BAD_CAP = "de00e487ccd4448d0f6569e49cdb182e6bf2e87ac2c271a20dc2bbe687422741"


def read(path, manifest):
    design, groups, end = check.read(path)
    batch = design["batch"]
    manifest[batch] = {
        "cases": len(groups), "stats_sha256": end["sha256"],
        "design_sha256": digest((path / "design.json").read_bytes()),
        "complete_sha256": digest((path / "complete.json").read_bytes()),
        "source_sha256": design.get("controller"),
    }
    if path.resolve() == (ARCHIVE / batch).resolve():
        with (ARCHIVE.parent / "EXPERIMENT_REGISTRY.csv").open(encoding="utf8") as f:
            registered = [row for row in csv.DictReader(f) if row["batch"] == batch]
        if registered:
            require(len(registered) == 1 and registered[0]["sha256"] == end["sha256"] and
                    all(registered[0][k] == manifest[batch][k] for k in ("design_sha256", "complete_sha256")),
                    f"registry mismatch for {batch}")
    if design.get("controller") == BAD_CAP or batch == "speed01":
        for group in groups.values():
            group.pop("cap14", None)
        manifest[batch]["excluded"] = "cap14"
    return groups


def development(windows, manifest):
    groups = {}
    for batch in Q09:
        part = read(ARCHIVE / batch, manifest)
        require(not set(part) & set(groups), "overlapping development machines")
        groups.update(part)
    speed = read(ARCHIVE / "speed01", manifest)
    cap = read(ARCHIVE / "speed02", manifest)
    require(len(groups) == 16800 and speed.keys() == cap.keys() and len(speed) == 2240, "incomplete grids")
    for key, g in speed.items():
        base = g["code"]
        require(base == cap[key]["code"] and base["trajectory"] == groups[key]["code"]["trajectory"],
                f"q09 differs for {key}")
        require(set(g) == {"code", "adapt", "early", "stride"}, "speed01 actor mismatch")
        g["cap14"] = cap[key]["cap14"]
        if key[1] == "short14":
            require(g["cap14"]["trajectory"] == base["trajectory"], "cap changed equal request")
    src = json.loads((windows / "source.json").read_bytes())
    path = windows / "windows.csv.gz"
    require(src["stats"] == {b: manifest[b]["stats_sha256"] for b in Q09} and
            src["rows"] == len(groups) and src["sha256"] == digest(path.read_bytes()), "window input mismatch")
    seen = set()
    with gzip.open(path, "rt", encoding="utf8", newline="") as f:
        for row in csv.DictReader(f):
            key = (int(row["seed"]), row["task"], row["kind"], row["stress"])
            require(key not in seen and key in groups and
                    row["trajectory"] == groups[key]["code"]["trajectory"], f"unpaired window {key}")
            seen.add(key)
            b = groups[key]["code"]
            b["window"] = {k: float(v) if v else None for k, v in row.items()
                           if k not in (*check.KEY, "trajectory")}
            if b["window"]["ordered"] is not None:
                b.update(ordered=bool(b["window"]["ordered"]), cross_complete=bool(b["window"]["cross_complete"]))
                if key in speed:
                    require(b["cross_complete"] == speed[key]["code"]["cross_complete"], "crossing mismatch")
    require(len(seen) == len(groups), "missing development windows")
    manifest["windows"] = src
    manifest["q09_identical_pairs"] = len(speed)
    return groups, speed


def mean(values):
    a = [v for v in values if v is not None]
    return sum(a) / len(a) if a else None


def p95(values):
    a = [v for v in values if v is not None]
    return float(np.percentile(a, 95)) if a else None


@lru_cache(maxsize=12)
def draws(n):
    # Each row resamples whole machines. Reuse across matched comparisons.
    return np.random.default_rng(80931).integers(n, size=(2000, n), dtype=np.int32)


def fall_change(pairs):
    by_machine = defaultdict(list)
    for a, b in pairs:
        by_machine[a["seed"]].append(int(b["fall"]) - int(a["fall"]))
    if len(by_machine) < 2:
        return None, None
    data = [by_machine[k] for k in sorted(by_machine)]
    delta = np.array(list(map(sum, data)), dtype=float)
    weights = np.array(list(map(len, data)), dtype=float)
    ix = draws(len(data))
    pct = delta[ix].sum(1) / weights[ix].sum(1) * 100
    return np.percentile(pct, [2.5, 97.5])


def phase(row):
    if not row["fall"]:
        return "none"
    task = row["task"]
    stop = 250 if task in REQUEST else 310 if task in TURN else 675 if task in ("stickL", "stickR") else None
    if stop is None:
        return "unknown"
    t = row["ticks"] - 1
    if t < 50:
        return "pre"
    if t < stop:
        return "moving"
    return "stop_after10" if row["first10"] is not None and row["first10"] < stop else "stop"


def partition(groups):
    parts = defaultdict(list)
    for (_, task, kind, _), g in groups.items():
        keys = [task, "all"]
        if task in REQUEST:
            keys.append("straight")
        elif task in TURN:
            keys.append("turn")
        for k in ("all", kind):
            for t in keys:
                parts[(k, t)].append(g)
    return parts


def common(pairs):
    return [(a, b) for a, b in pairs if a["task"] in REQUEST and a["ticks"] == b["ticks"] == 350]


def paired(pairs, task):
    counts = Counter()
    phases = Counter()
    for a, b in pairs:
        counts.update(check.pair(a, b))
        phases[phase(b)] += 1
        for tag in ("distance", "steps", "brake", "both_feet", "settle", "vx", "vy", "w"):
            counts["failed_" + tag] += tag in b["errors"]
            counts["new_" + tag] += tag in b["errors"] and tag not in a["errors"]
    lows, highs = fall_change(pairs)
    drive = [b for _, b in pairs]
    complete = common(pairs) if task in REQUEST else []
    v0, v1 = ([r[i]["dx"] / 4 for r in complete] for i in (0, 1))
    stops = [(a["stop_mm"], b["stop_mm"]) for a, b in pairs
             if a["stop_mm"] is not None and b["stop_mm"] is not None]
    fields = ("n", "base_pass", "passed", "lost", "gained", "base_fall", "fall", "rescued",
              "full_rescue", "new_fall", "base_hard", "hard", "new_hard", "new_slide_flag",
              "new_support_flag", "new_limit_flag", "new_refused_flag", "new_jump",
              "changed", "protected", "active", "on_success",
              "failed_distance", "new_distance", "failed_steps", "new_steps", "failed_brake", "new_brake",
              "failed_both_feet", "new_both_feet", "failed_settle", "new_settle",
              "failed_vx", "new_vx", "failed_vy", "new_vy", "failed_w", "new_w")
    return {
        "machines": len({r["seed"] for r in drive}), **{k: counts[k] for k in fields},
        "fall_pct": 100 * counts["fall"] / counts["n"], "fall_machines": len({r["seed"] for r in drive if r["fall"]}),
        "new_fall_machines": len({b["seed"] for a, b in pairs if b["fall"] and not a["fall"]}),
        "fall_diff_pp": 100 * (counts["fall"] - counts["base_fall"]) / counts["n"],
        "fall_diff_lo": lows, "fall_diff_hi": highs,
        "before_move": phases["pre"], "moving_fall": phases["moving"],
        "stop_fall": phases["stop"] + phases["stop_after10"],
        "new_moving_fall": sum(not a["fall"] and phase(b) == "moving" for a, b in pairs),
        "new_stop_fall": sum(not a["fall"] and phase(b).startswith("stop") for a, b in pairs),
        "stop_fall_first10_earlier": phases["stop_after10"], "unclassified_fall": phases["unknown"],
        "refusal": sum(r["refused"] for r in drive),
        "cross_n": sum("cross_complete" in r for r in drive),
        "base_cross": counts["base_cross"], "cross": counts["cross"],
        "speed_n": len(complete), "v0_mps": mean(v0), "v1_mps": mean(v1),
        "dx0_m": mean(v * 4 for v in v0), "dx1_m": mean(v * 4 for v in v1),
        "attainment_pct": 100 * mean(v1) / REQUEST[task] if v1 else None,
        "vx_err_mean_mps": mean(r["vx_err"] for r in drive),
        "slip_p95_mm": p95(r["slip_mm"] for r in drive),
        "stop_n": len(stops), "stop0_p95_mm": p95(x for x, _ in stops),
        "stop1_p95_mm": p95(x for _, x in stops),
        "tilt_p95_deg": p95(r["tilt"] for r in drive),
        "load_mean": mean(r["power_proxy"] for r in drive),
        "load_p95": p95(r["power_proxy"] for r in drive),
    }


def review(groups, actors):
    for actor in actors:
        for (kind, task), selected in partition(groups).items():
            pairs = [(r["code"], r[actor]) for r in selected]
            yield dict(actor=actor, kind=kind, task=task, **paired(pairs, task))


def motion(groups):
    for (kind, task), group in partition(groups).items():
        if task not in REQUEST and task not in TURN:
            continue
        a = [g["code"] for g in group]
        m = [r["window"] for r in a]
        full = [w for w in m if w["move_finished"]]
        t = 4 if task in REQUEST else 5.2
        phases = Counter(map(phase, a))
        yield dict(
            kind=kind, task=task, n=len(m), passed=sum(r["success"] for r in a),
            fall=sum(r["fall"] for r in a), moving_fall=phases["moving"],
            stop_fall=phases["stop"] + phases["stop_after10"],
            stop_fall_first10_earlier=phases["stop_after10"],
            dx_to_end_or_abort_m=mean(w["world_dx_m"] for w in m),
            forward_to_end_or_abort_m=mean(w["forward_m"] for w in m),
            full_move_n=len(full), forward_mps=mean(w["forward_m"] / t for w in full),
            world_x_mps=mean(w["world_dx_m"] / t for w in full) if task in REQUEST else None,
            after_1s_mps=mean(w["after_1s_forward_mps"] for w in full),
            last_400ms_mps=mean(w["last_400ms_forward_mps"] for w in full),
            peak_move_tilt_p95_deg=p95(w["move_tilt_deg"] for w in m),
            mean_move_load=mean(w["move_load"] for w in m),
            stop_n=sum(w["stop_window_m"] is not None for w in m),
            partial_stop_p95_mm=p95(1000*w["stop_window_m"] for w in m if w["stop_window_m"] is not None),
            peak_stop_tilt_p95_deg=p95(w["stop_tilt_deg"] for w in m),
            mean_stop_load=mean(w["stop_load"] for w in m),
        )


def requested(groups):
    for kind in sorted({k[2] for k in groups}):
        for fast, slow in (("short30", "short20"), ("short30", "short14"), ("short20", "short14")):
            pairs = [(g["code"], groups[(seed, slow, kind, stress)]["code"])
                     for (seed, task, floor, stress), g in groups.items() if floor == kind and task == fast]
            require(all(all(a[k] == b[k] for k in ("family", "lag", "imu", "surface", "stress"))
                        for a, b in pairs), "unpaired commands")
            mids = [(a["window"], b["window"]) for a, b in pairs
                    if a["window"]["move_finished"] and b["window"]["move_finished"]]
            lo, hi = fall_change(pairs)
            yield dict(
                kind=kind, faster=fast, slower=slow, n=len(pairs),
                fast_fall=sum(a["fall"] for a, _ in pairs), slow_fall=sum(b["fall"] for _, b in pairs),
                avoided=sum(a["fall"] and not b["fall"] for a, b in pairs),
                introduced=sum(b["fall"] and not a["fall"] for a, b in pairs),
                fall_diff_pp=100 * mean(int(b["fall"]) - int(a["fall"]) for a, b in pairs),
                lo_pp=lo, hi_pp=hi,
                fast_pass=sum(a["success"] for a, _ in pairs), slow_pass=sum(b["success"] for _, b in pairs),
                gained=sum(not a["success"] and b["success"] for a, b in pairs),
                lost=sum(a["success"] and not b["success"] for a, b in pairs),
                common_motion_n=len(mids), fast_v_mps=mean(a["world_dx_m"]/4 for a, _ in mids),
                slow_v_mps=mean(b["world_dx_m"]/4 for _, b in mids),
                fast_move_fall=sum(phase(a) == "moving" for a, _ in pairs),
                slow_move_fall=sum(phase(b) == "moving" for _, b in pairs),
                fast_stop_fall=sum(phase(a).startswith("stop") for a, _ in pairs),
                slow_stop_fall=sum(phase(b).startswith("stop") for _, b in pairs),
                fast_dx_all_m=mean(a["window"]["world_dx_m"] for a, _ in pairs),
                slow_dx_all_m=mean(b["window"]["world_dx_m"] for _, b in pairs),
            )


def table(rows):
    out = StringIO(newline="")
    for i, row in enumerate(rows):
        if i == 0:
            writer = csv.DictWriter(out, list(row), lineterminator="\n")
            writer.writeheader()
        writer.writerow({k: format(v, ".8g") if isinstance(v, (float, np.floating)) else v for k, v in row.items()})
    return out.getvalue().encode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--batch", type=Path, help="one completed v2.trial folder")
    parser.add_argument("--actor", action="append", help="policy in --batch (repeatable)")
    parser.add_argument("--windows", type=Path, default=HERE / "windows")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--check", action="store_true", help="verify existing tables byte for byte")
    args = parser.parse_args()
    outputs, manifest = {}, {}
    if args.batch:
        groups = read(args.batch, manifest)
        actors = args.actor or list(next(iter(groups.values())))
        require(set(actors) <= set(next(iter(groups.values()))), "missing or invalid actor")
        outputs["paired.csv"] = table(review(groups, actors))
    else:
        require(not args.actor, "--actor requires --batch")
        groups, paired_grid = development(args.windows, manifest)
        outputs["q09.csv"] = table(review(groups, ["code"]))
        outputs["movement.csv"] = table(motion(groups))
        outputs["requests.csv"] = table(requested(groups))
        outputs["paired.csv"] = table(review(paired_grid, ["code", "adapt", "early", "stride", "cap14"]))
    meta = {"input": manifest, "output": {n: digest(data) for n, data in outputs.items()}}
    outputs["manifest.json"] = (json.dumps(meta, indent=2, sort_keys=True) + "\n").encode()
    if not args.check:
        args.out.mkdir(parents=True, exist_ok=False)
    for name, data in outputs.items():
        dest = args.out / name
        if args.check:
            require(dest.read_bytes() == data, f"different results {name}")
        else:
            with dest.open("xb") as f:
                f.write(data)
        print(name, len(data))


if __name__ == "__main__":
    main()
