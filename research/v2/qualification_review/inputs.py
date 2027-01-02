"""Bind per-suite archive identities before opening any stats stream.

Checks archived manifests against each other, never against today's checkout.
"""
from dataclasses import dataclass
from itertools import product
from pathlib import Path
import re

from terrain.gate import number, require
from v2 import check
from v2.regress.audit import load
from v2.summary.evidence import Q09, REFS, SUITES, preflight

PANELS = (*SUITES, "regress")
FINAL_NAMES = dict(main="final_main", stresses="final_stress", forward="final_forward")
TRIAL_FILES = {"v2/trial.py", "terrain/bench.py", "terrain/panel.py", "terrain/contact.py",
               "sim/frozen_env.py", "experiment01/score.py", "experiment01/revision.py"}
EXTRA_FILES = {"v2/regress/harness.py", "v2/regress/audit.py", "v2/regress/run.py", "rise/run.py",
               "reverse/run.py", "sim/native.py", "experiment01/engine.c", "rise/lab.py", "rise/rise.c",
               "terrain/bench.py", "terrain/contact.py", "sim/frozen_env.py", "experiment01/score.py",
               "experiment01/revision.py"}
ROOT = Path(__file__).resolve().parents[2]


def archive(stem):
    require(re.fullmatch(r"[A-Za-z0-9_-]+", stem), "unsafe archive name")
    return [ROOT / ("v2/regress/evidence" if p == "regress" else "v2/evidence") / (stem+"_"+p)
            for p in PANELS]


def digest(data):
    return check.digest(data)


def hash_ok(s):
    return isinstance(s, str) and re.fullmatch("[0-9a-f]{64}", s)


def identity(name, source, knobs):
    require(re.fullmatch("[a-zA-Z0-9_.-]+", name) and name not in REFS, "candidate name")
    require(hash_ok(source) and type(knobs) is list and len(knobs) == 12 and
            all(number(x) for x in knobs), "candidate identity")
    return name, source, tuple(knobs)


def regression_grid(start, count):
    """Validate the historical full regression design without importing the simulator."""
    require(type(count) is int and 1 <= count <= 256, "invalid regression machine count")
    speeds = [19, 20, 21, 25, 30, 34, 35, 36, 39, 40, 41, 55, 80, 110, 144, 145, 146, 160, 230]
    special = "push jitter tap mixL mixR return returnLight L R sideL sideR wideL wideR".split()
    core = [21, 34, 36, 41, 80, 160, "jitter", "push", "mixL", "mixR", "return", "returnLight"]
    for i in range(count):
        s = start+i
        for task in speeds+special:
            yield ["reverse", s, task, "wood", "base"]
        for task, k in product(core, ("mat", "enter")):
            yield ["reverse", s, task, k, "base"]
        if i < 4*((3*count+31)//32):
            for task, k, stress in product((34, 36, 80, 160, "jitter", "return", "returnLight"),
                                           ("wood", "mat"), ("base", "bus", "weak", "zero", "combo")):
                yield ["reverse_stress", s+512, task, k, stress]
        for wait, prior, stress, kind in [(0, False, "base", "wood"), (77, False, "base", "wood"),
                                          (109, True, "base", "wood"), (250, False, "combo", "wood"),
                                          (109, False, "base", "mat")]:
            yield ["rise", s+1000, wait, prior, stress, kind]
        for stress in ("base", "weak", "zero", "drop", "combo"):
            yield ["rise", s+1000, 109, False, stress, "wood"]
        yield ["rise", s+1000, 109, False, "base", "split"]


@dataclass
class Bundle:
    paths: dict
    design: dict
    end: dict
    records: dict
    actor: str
    key: tuple
    stage: str
    start: int


def header(path):
    raw = (path/"design.json").read_bytes()
    result = (path/"complete.json").read_bytes()
    d, e = load(raw), load(result)
    require(digest(raw) == e["design_sha256"], f"design hash {path.name}")
    require(hash_ok(e["sha256"]) and digest((path/"source.c").read_bytes()) == d["controller"],
            f"source hash {path.name}")
    require(isinstance(d["source"], dict) and all(map(hash_ok, d["source"].values())),
            "missing archived evaluator fingerprints")
    require(re.fullmatch("[a-zA-Z0-9_-]+", d["batch"]) and re.fullmatch("[a-f0-9]{40}", d["version"]),
            "invalid batch or Git id")
    record = dict(batch=d["batch"], version=d["version"], cases=len(d["cases"]),
                  controller=d["controller"], design_sha256=digest(raw), complete_sha256=digest(result),
                  sha256=e["sha256"], start=d["start"], evaluator=d["source"], workers=d["workers"])
    return d, e, record


def read_freeze(path):
    raw = path.read_bytes()
    f = load(raw)
    require(hash_ok(f["protocol"]) and set(f["development"]) == set(PANELS), "freeze provenance")
    require(digest((path.parent/"source.c").read_bytes()) == f["source"] and
            load((path.parent/"knobs.json").read_bytes()) == {f["actor"]: f["knobs"]},
            "source.c or knobs.json differs from freeze")
    identity(f["actor"], f["source"], f["knobs"])
    return f, digest(raw)


def bundle(paths, freeze=None, freeze_hash=None, reg_count=None):
    paths = dict(zip(PANELS, map(Path, paths), strict=True))
    require(len({p.resolve() for p in paths.values()}) == 4, "a panel was supplied twice")
    designs, ends, files = {}, {}, {}
    for k, path in paths.items():
        designs[k], ends[k], files[k] = header(path)
    stage = "development" if freeze is None else "frozen"
    main = designs["main"]
    actor, = set(main["variants"])-set(REFS)
    key = identity(actor, main["controller"], main["variants"][actor])
    start = min(case[0] for case in main["cases"])
    if freeze is not None:
        require(start == 9780000 and reg_count is not None, "missing frozen regression count")
        require(key == identity(freeze["actor"], freeze["source"], freeze["knobs"]), "frozen identity")
    seen = set()
    for j, panel in enumerate(SUITES):
        d = designs[panel]
        seeds = preflight(d, panel, actor, freeze)
        require(min(seeds) == start + j*1000 and not seeds & seen, f"misaligned {panel} machines")
        seen.update(seeds)
        require(set(d["variants"])-set(REFS) == {actor} and
                key == identity(actor, d["controller"], d["variants"][actor]), "mixed controller")
        require(TRIAL_FILES <= set(d["source"]) and d["source"] == main["source"] and
                d["platform"] == main["platform"], "evaluation drift inside a bundle")
        if freeze is not None:
            require(d["batch"] == FINAL_NAMES[panel], "wrong frozen batch")
        for field, wanted in (("--start", start), ("--count", len(seeds))):
            args = d.get("args") or []
            if field in args and panel == "main":
                require(int(args[args.index(field)+1]) == wanted, f"declared {field} mismatch")
        files[panel]["machines"] = len(seeds)
        files[panel]["actors"] = list(d["variants"])
    r = designs["regress"]
    require(r["stage"] == stage and r["panel"] == "full" and r["monitor"] is False and
            r["platform"] == main["platform"], "wrong regression stage, profile or platform")
    require(identity(r["actor"], r["controller"], r["knobs"]) == key and
            r["freeze_sha256"] == freeze_hash, "wrong regression package")
    require(hash_ok(r["bridge"]) and EXTRA_FILES <= set(r["source"]), "regression evaluator manifest")
    for f in set(main["source"]) & set(r["source"]):
        require(r["source"][f] == main["source"][f], f"regression differs at {f}")
    for f, h in Q09.items():
        require(r["source"]["policies/night01_main/"+f] == h, "wrong q09 regression baseline")
    require(r["first_seed"] == start+3000 and (reg_count is None or r["count"] == reg_count),
            "unexpected regression seed block or count")
    require(r["cases"] == list(regression_grid(start+3000, r["count"])), "incomplete regression grid")
    seeds = {case[1] for case in r["cases"]}
    require(not seeds & seen, "overlapping regression machines")
    if freeze is None:
        require(all(9610000 <= s < 9670000 for s in seeds), "outside development scope")
    files["regress"].update(machines=len(seeds), count=r["count"], bridge=r["bridge"],
                            freeze_sha256=freeze_hash)
    return Bundle(paths, designs, ends, files, actor, key, stage, start)
