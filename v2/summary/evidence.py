"""Validate a single controller and the registered case grids before reporting."""

from itertools import product
import json
from pathlib import Path
import re

from terrain.gate import number, require, unique
from v2 import check

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SUITES = ("main", "stresses", "forward")
REFS = ("code", "export", "execution")
KINDS = "wood mat enter exit split splitR patch".split()
TASKS = "short14 short20 short30 turnL turnR".split()
Q09 = {"controller.c": "4cc819712985a3ea84643a7994125f91cbec22a689bbee071594f30eab151cf0",
       "constants.bin": "3e701ad5608849635a665de130975db33573feb67e2eaabb2c196a6f5af3d437"}
VELSTAND = "1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f"


def grid(suite, first, count):
    """Mirror the fixed terrain.panel.suite grids without importing the engine."""
    def block(offset, n, tasks, kinds="wood", stresses="base"):
        return product(range(first + offset, first + offset + n), tasks.split(), kinds.split(), stresses.split())

    if suite == "main":
        yield from product(range(first, first + count), TASKS, KINDS, ["base"])
    elif suite == "stresses":
        yield from block(0, 12, "short14 short30 turnL turnR", "wood mat enter exit",
                         "base bus zero combo left right mass all")
        yield from block(100, 12, "short14 short30 turnL turnR", "wood slick mat shear firm deep")
    elif suite == "forward":
        yield from block(0, 16, "short14 short20 short30 stickL stickR", "wood", "base combo all")
        yield from block(0, 12, "long16 long20")
        yield from block(0, 4, "stand cycle")
        yield from block(20, 8, "stickL stickR", "wood mat enter exit", "base all")
        yield from block(40, 4, "long16 long20", "wood mat enter exit")
    else:
        raise ValueError("unknown suite")


def preflight(d, suite, actor, freeze):
    """Check declared experiment scope before opening the outcome stream."""
    stage = "frozen" if freeze is not None else "development"
    require(d["stage"] == stage, f"{suite}: expected {stage}")
    require(d["extended"] is (suite != "main"), f"{suite}: extended mode")
    require(d["baseline"] == Q09 and d["controller"], f"{suite}: wrong q09 or no source")
    require(d["velstand"] == (VELSTAND if d["reference"] else None), f"{suite}: wrong model")
    require(not d["reference"] or suite == "main", "references unsupported outside main")
    variants = d["variants"]
    require(actor not in REFS and actor in variants, f"{suite}: unknown candidate {actor}")
    require(len(variants[actor]) == 12 and all(map(number, variants[actor])), "invalid knobs")
    require(all(variants[k] is None for k in REFS if k in variants), "invalid reference parameters")
    require(not (actor == "cap14" and d["controller"] ==
                 "de00e487ccd4448d0f6569e49cdb182e6bf2e87ac2c271a20dc2bbe687422741"),
            "invalid cap14 control")
    keys = {tuple(row) for row in d["cases"]}
    seeds = {s for s, _, _, _ in keys}
    require(seeds and all(type(s) is int for s in seeds), "invalid machine IDs")
    require(len(keys) == len(d["cases"]), "duplicate design cases")
    if freeze is None:
        require(all(9610000 <= s < 9670000 for s in seeds), "outside development scope")
        first = min(seeds)
        n = len(seeds)
    else:
        first = 9780000 + 1000 * SUITES.index(suite)
        n = 128
        refs = REFS if suite == "main" else ("code",)
        require(set(variants) == {actor, *refs}, "frozen suite missing references or extra candidate")
        require(freeze["actor"] == actor and d["controller"] == freeze["source"] and
                variants[actor] == freeze["knobs"], "different from frozen package")
    require(keys == set(grid(suite, first, n)), f"{suite}: incomplete or wrong grid")
    return seeds


def supplemental(r):
    """Verify secondary views without changing any original grade."""
    t = r["task"]
    if r["kind"] in ("enter", "exit"):
        arrival = r["arrival"]
        require((arrival is not None) == r["ordered"] and
                (arrival is None or 0 <= arrival < r["ticks"]), "crossing chronology")
        require(type(r["after_steps"]) is int and 0 <= r["after_steps"] <= r["steps"],
                "crossing alternations")
        valid = bool(r["ordered"] and r["after_steps"] and r["ended_across"] and r["success"])
        require(r["cross_complete"] is valid, "inconsistent crossing")
    if t.startswith("long"):
        require((r["peak_y"] > .50) == ("lateral" in r["errors"]), "incorrect 50 cm test")
        require(r["advanced30"] is (r["success"] and r["peak_y"] <= .30), "incorrect 30 cm test")
    if t == "cycle":
        n = r["completed_cycles"]
        require(0 <= n <= 50 and (n == 50) == ("truncated" not in r["errors"]), "cycle count")
        require((r["brake95_mm"] is None) == (n == 0), "missing cycle P95")
    if t == "stand":
        require((r["ticks"] == 30000) == ("truncated" not in r["errors"]), "stand duration")


def read_all(paths, actor, freeze_file):
    require(re.fullmatch(r"[a-zA-Z0-9_.-]+", actor), "unsafe actor label")
    require(set(paths) in ({"main"}, set(SUITES)), "provide both stresses and forward")
    manifest = {"actor": actor, "stage": "development", "inputs": {}}
    freeze = None
    if freeze_file is not None:
        require(set(paths) == set(SUITES), "frozen reporting requires all three suites")
        raw = freeze_file.read_bytes()
        freeze = json.loads(raw, object_pairs_hook=unique)
        require(freeze and freeze["actor"] == actor, "wrong frozen actor")
        manifest.update(freeze_sha256=check.digest(raw), stage="frozen")
    declared = {}
    previous = set()
    for suite, path in paths.items():
        raw = (path / "design.json").read_bytes()
        d = json.loads(raw, object_pairs_hook=unique)
        seeds = preflight(d, suite, actor, freeze)
        require(not previous.intersection(seeds), "overlapping suite machines")
        previous.update(seeds)
        if declared:
            main = declared["main"][0]
            require(all(main[k] == d[k] for k in ("controller", "source", "platform", "baseline")) and
                    main["variants"][actor] == d["variants"][actor], "cross-suite package mismatch")
        declared[suite] = d, check.digest(raw)
    suites = {}
    for suite, path in paths.items():
        d, groups, end = check.read(path)
        require(d == declared[suite][0] and end.get("design_sha256") == declared[suite][1],
                f"{suite}: changed or missing design digest")
        for group in groups.values():
            for r in group.values():
                supplemental(r)
        manifest["inputs"][suite] = dict(
            batch=d["batch"], git_at_manifest=d["version"], stats_sha256=end["sha256"],
            design_sha256=end["design_sha256"], complete_sha256=check.digest((path / "complete.json").read_bytes()),
            cases=len(groups), machines=len({k[0] for k in groups}), actors=list(d["variants"]))
        suites[suite] = groups
    main = declared["main"][0]
    manifest.update(controller=main["controller"], knobs=main["variants"][actor], baseline=main["baseline"],
                    model=main["velstand"], platform=main["platform"], simulation=main["source"])
    return suites, manifest
