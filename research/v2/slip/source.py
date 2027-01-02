"""Read the sealed development screens, then select diagnostic contrasts."""
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np
from v2 import check, scan

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RUNS = ROOT / "runs/v2"
BATCHES = ("hybrid03", "envelope07", "gate13")
ACTORS = {"hybrid03": "g22", "envelope07": "r122"}
KEY = check.KEY
require = check.require


def sha(data):
    return hashlib.sha256(data).hexdigest()


def key(row):
    return tuple(row[k] for k in KEY)


def tag(row):
    return "-".join(map(str, key(row)))


def new(a, b):
    return "slide" not in a["hard"] and "slide" in b["hard"]


def screen(batch, bases):
    directory = RUNS / batch
    design = (directory / "design.json").read_bytes()
    d = json.loads(design)
    require(d["stage"] == ("development_replay" if batch == "gate13" else "dev_interventions"), "stage")
    require(d["batch"] == batch and sha((directory / "source.c").read_bytes()) == d["controller"], "source")
    end = json.loads((directory / "complete.json").read_bytes())
    require(end["design_sha256"] == sha(design), "design digest")
    data = (directory / "stats.jsonl").read_bytes()
    require(sha(data) == end["sha256"], "results digest")
    if batch != "gate13":
        require(d["baseline"] == sha((RUNS / "scan/design.json").read_bytes()), "scan mismatch")
    rows = {}
    for line in data.splitlines():
        b = json.loads(line)
        if batch in ACTORS and b["actor"] != ACTORS[batch]:
            continue
        k = key(b)
        require(k in bases and 9610000 <= k[0] < 9670000, "undeclared case")
        a = bases[k]
        require(all(a[j] == b[j] for j in ("surface", "imu", "lag", "family")), "pair")
        require((b["actor"], k) not in rows, "duplicate")
        rows[b["actor"], k] = a, b
    for actor in ([ACTORS[batch]] if batch in ACTORS else d["variants"]):
        before = end["changes"][actor]["all"]
        after = Counter()
        for a, b in rows.values():
            if b["actor"] == actor:
                after.update(check.pair(a, b))
        require(dict(after) == before, f"tally mismatch {actor}")
    return d, end, list(rows.values())


def load():
    rows, x = scan.data()
    bases = {key(r): r for r in rows}
    require(len(bases) == 16800 and all(9610000 <= k[0] < 9650000 for k in bases), "scan scope")
    gate_bases = {}
    d = json.loads((RUNS / "gate13/design.json").read_bytes())
    require(set(d["banks"]) == {"bank_pressure", "bank_endurance"}, "gate13 banks")
    for bank, expected in d["banks"].items():
        path = RUNS / bank
        design = json.loads((path / "design.json").read_bytes())
        require(design["stage"] == "development" and
                all(9640000 <= k[0] < 9670000 for k in design["cases"]), "bank scope")
        _, g, end = check.read(path)
        require(end["sha256"] == expected, "bank mismatch")
        gate_bases.update({k: group["code"] for k, group in g.items()})
    screens = {name: screen(name, gate_bases if name == "gate13" else bases) for name in BATCHES}
    return x, screens


def stop(r):
    task = r["task"]
    if task.startswith("short"):
        return 250
    if task.startswith("turn"):
        return 310
    if task.startswith("stick"):
        return 675
    return None


def features(o):
    """Only channels present before the current command is applied, no ground truth."""
    hips = [0, 1, 2, 3, 4, 9, 10, 11, 12, 13]
    err = o[34:48] - o[6:20]
    return {
        "omega": np.linalg.norm(o[:3]), "pitch_rate": o[1], "yaw_rate": o[2],
        "gravity_x": o[3], "gravity_y": o[4], "radius": np.hypot(o[3], o[4]),
        "forecast": o[3] + np.clip(.055 * (o[2] * o[4] - o[1] * o[5]), -.15, .15),
        "leg_err": np.linalg.norm(err[hips]), "leg_vel": np.linalg.norm(o[20:34][hips]),
        "knee_sum": o[9] + o[18], "ankle_sum": o[10] + o[19],
        "knee_err": np.hypot(err[3], err[12]), "ankle_err": np.hypot(err[4], err[13]),
        "knee_diff": o[9] - o[18], "ankle_diff": o[10] - o[19],
    }


def pre(a, b, x):
    t = b["first_trigger"]
    require(0 < t < a["ticks"], "trigger")
    o = scan.sliced(a, x)[t].astype(float)
    age = t - stop(a)
    require((o[48] == 0) == (age >= 0), "incorrect stop")
    return dict(**{k: a[k] for k in KEY}, actor=b["actor"], first=t, age=age,
                old_slide="slide" in a["hard"], slide="slide" in b["hard"],
                new_slide=new(a, b), base_fall=a["fall"], fall=b["fall"],
                saved=a["fall"] and not b["fall"], complete=a["fall"] and b["success"],
                new_fall=not a["fall"] and b["fall"], passed=b["success"], base_pass=a["success"],
                **features(o))


def choose(x, screens):
    """Full coverage of g22 additions and full rescues. Match contrast episodes with replacement."""
    actions = screens["hybrid03"][2]
    cases = [(a, b, pre(a, b, x)) for a, b in actions]
    targets = [r for _, _, r in cases if r["new_slide"]]
    primary = {key(r) for r in targets}
    selected = {key(r): "new_slide" if r["new_slide"] else "full_rescue"
                for _, _, r in cases if r["new_slide"] or r["complete"]}
    matches = []
    for target in targets:
        for mode in ("full", "partial"):
            def distance(other):
                scaled = [(target[f] - other[f]) / scale for f, scale in
                          (("gravity_x", .035), ("gravity_y", .07), ("pitch_rate", .9),
                           ("leg_vel", 5.), ("leg_err", .6), ("age", 15))]
                return (sum(z * z for z in scaled) + 6 * (target["task"] != other["task"]) +
                        2 * (target["kind"] != other["kind"]), key(other))
            options = [r for _, _, r in cases if r["seed"] != target["seed"] and
                       (r["age"] >= 0) == (target["age"] >= 0) and r["saved"] and not r["slide"]
                       and r["complete"] == (mode == "full")]
            best = min(options, key=distance)
            selected.setdefault(key(best), "partial_rescue")
            matches.append(dict(target=tag(target), control=tag(best), mode=mode,
                                same_task=best["task"] == target["task"], same_ground=best["kind"] == target["kind"],
                                age_delta=best["age"] - target["age"], cost=distance(best)[0]))
    jobs = [("hybrid03", a, b, selected[key(b)]) for a, b in actions if key(b) in selected]
    for a, b in screens["envelope07"][2]:
        if key(b) in primary or (a["fall"] and b["success"]):
            jobs.append(("envelope07", a, b, "matched_g22" if key(b) in primary else "full_rescue"))
    groups = {}
    for a, b in screens["gate13"][2]:
        if new(a, b):
            groups.setdefault((key(b), b["trajectory"]), []).append((a, b))
    links = []
    for _, pairs in groups.items():
        a, b = min(pairs, key=lambda p: p[1]["actor"])
        jobs.append(("gate13", a, b, "new_slide"))
        links.append(dict(case=tag(b), trajectory=b["trajectory"], replay=b["actor"],
                          actors=" ".join(sorted(z["actor"] for _, z in pairs))))
    require(100 <= len(jobs) + len({key(a) for batch, a, _, _ in jobs if batch == "gate13"}) <= 300, "budget")
    return jobs, matches, links
