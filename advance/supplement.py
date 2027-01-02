"""Release tables from sealed supplementary trials, keeping progress and gains separate."""

import argparse
import json
from collections import defaultdict
from pathlib import Path

# The collection scripts are part of the signed-off design. Keep their bytes
# intact and route both public commands through the same checked tables.
from . import _extra_v1 as extra
from . import _reverse_v1 as reverse
from .totals import (
    COMMANDS,
    HASH,
    KEYS,
    WAVES,
    dump,
    locked,
    median,
    paired,
    sha,
    writecsv,
)
from .verify import records


def report(path, groups, rear):
    out = []
    for key, g in groups.items():
        p = paired(g, 2)
        p["added_passes"] = p.pop("gain")
        for i, name in enumerate(KEYS):
            a = [z[i] for c, z in g]
            f = [x for x in a if x["fall"]]
            row = dict(zip(("task", "rate", "impulse"), key))
            row.update(
                actor=name,
                n=len(a),
                machines=len({c[0] for c, z in g}),
                fall=len(f),
                fallen_machines=len({c[0] for c, z in g if z[i]["fall"]}),
                success=sum(x["success"] for x in a),
                limit=sum(x["limit"] if rear else "limit" in x["hard"] for x in a),
                slip=median([x["slip"] for x in a]),
            )
            if rear:
                gaps = [x["gap23"] for x in a if x["gap23"] is not None]
                row.update(
                    clean_also=sum(x["nominal"] for x in f),
                    brake=sum(x["braking"] for x in f),
                    short_calm=sum(x["calm_live"] for x in f),
                    hard=sum(bool(x["hard"]) for x in a),
                    refused=sum(x["refused"] for x in a),
                    pre_progress=median([x["progress"] for x in a]),
                    abs_yaw=median([abs(x["yaw400"]) for x in a]),
                    switch_n=len(gaps),
                    gap_median=median(gaps),
                )
            else:
                row.update(
                    before_second=sum(x["first_fall"] for x in a)
                    if key[-1] == "twice"
                    else None,
                    survivor_progress=median([x["gain"] for x in a if not x["fall"]])
                    if key[1]
                    else None,
                )
            row.update({k: v if i == 1 else None for k, v in p.items()})
            out.append(row)
        _b, t, r = out[-3:]
        assert t["fall"] - r["fall"] == p["extra"] - p["saved"]
        assert t["success"] - r["success"] == p["added_passes"] - p["lost"]
    writecsv(path / "summary.csv", out)
    print(path.name, len(out), "rows", sum(x["n"] for x in out), "episodes")


def check(path, tool, src):
    meta = json.loads((path / "design.json").read_bytes())
    assert (
        meta["controller"] == sha(src.encode())
        and meta["execution"] == HASH
        and meta["actors"] == list(KEYS)
    )
    assert meta["extra" if tool == extra else "analysis"] == sha(
        Path(tool.__file__).read_bytes().replace(b"\r\n", b"\n")
    )
    return meta


def more(src):
    groups = defaultdict(list)
    pref = {}
    for tag, jobs in extra.schedule():
        path = extra.EXTRA / tag
        meta = check(path, extra, src)
        assert meta["jobs"] == json.loads(dump(jobs))
        for job, (spec, values) in zip(jobs, records(path), strict=True):
            assert json.loads(dump(job)) == spec
            c, rate, twice = job
            key = (c[1] if rate else "motion", rate, "twice" if twice else c[-1])
            z = [values[k] for k in KEYS]
            prefix = tuple(x["prefix"] for x in z)
            assert pref.setdefault((c[0], c[1], rate), prefix) == prefix
            groups[key].append((c, z))
    assert len(pref) == 10080 + 1296 * 4
    report(extra.EXTRA, groups, False)
    tasks = defaultdict(list)
    for (_, rate, j), g in groups.items():
        if not rate:
            for c, z in g:
                tasks[(c[1], rate, j)].append((c, z))
    out = []
    for key, g in tasks.items():
        assert len(g) == 4320
        for i, k in enumerate(KEYS):
            out.append(
                {
                    "task": key[0],
                    "Ns": key[-1],
                    "actor": k,
                    "n": len(g),
                    "falls": sum(z[i]["fall"] for c, z in g),
                    "machines": len({c[0] for c, z in g if z[i]["fall"]}),
                    "passed": sum(z[i]["success"] for c, z in g),
                }
            )
    writecsv(extra.EXTRA / "tasks.csv", out)


def back(src):
    path = reverse.ROOT_R
    spec = list(reverse.design())
    meta = check(path, reverse, src)
    assert meta["identities"] == json.loads(dump(spec))
    groups = defaultdict(list)
    subsets = defaultdict(list)
    weak = []
    for i in range(6):
        stack = iter(records(path / f"part{i}"))
        for identity in spec[288 * i : 288 * (i + 1)]:
            waves = defaultdict(list)
            for ns in [0.0] + reverse.INTENSITY:
                for wave in WAVES if ns else ["hit"]:
                    c, z = next(stack)
                    assert tuple(c) == (*identity, wave, ns)
                    if not ns:
                        nominal = z
                    for x, n in zip(z, nominal, strict=True):
                        assert x["prefix"] == n["prefix"]
                        x["nominal"] = n["fall"]
                    groups["back", 0.0, ns].append((c, z))
                    if ns:
                        waves[wave].append((c, z))
                    if ns not in (0.14, 0.24):
                        continue
                    a, b = z[1:]
                    masks = ["all", "floor/" + c[2], "phase/" + a["phase"]]
                    if min(a["progress"], b["progress"]) >= 0.4:
                        masks.append("moving")
                        if (
                            abs(a["progress"] - b["progress"])
                            * abs(COMMANDS["back"][0])
                            <= 0.04
                        ):
                            masks.append("speed")
                            if a["phase"] == b["phase"]:
                                masks.append("matched")
                    for k in masks:
                        subsets[k].append((c, z))
            for wave, g in waves.items():
                for j, (c, z) in enumerate(g):
                    if c[-1] not in (0.14, 0.24):
                        continue
                    for l, x in enumerate(z):
                        if not x["fall"]:
                            continue
                        other = next(
                            ((y[-1], a[l]) for y, a in g[j + 1 :] if not a[l]["fall"]),
                            None,
                        )
                        weak.append(
                            {
                                "seed": c[0],
                                "actor": KEYS[l],
                                "wave": wave,
                                "Ns": c[-1],
                                "fall_nominal": x["nominal"],
                                "brake": x["braking"],
                                "calm": x["calm_live"],
                                "progress": x["progress"],
                                "yaw": x["yaw400"],
                                "gap": x["gap23"],
                                "rate": x["rate"],
                                "loaded": x["loaded"],
                                "next_safe": other[0] if other else None,
                                "next_passed": other[1]["success"] if other else None,
                            }
                        )
        assert next(stack, None) is None
    report(path, groups, True)
    writecsv(path / "weak.csv", weak)
    out = []
    for k, g in subsets.items():
        for i, name in enumerate(KEYS):
            for flag in [False, True]:
                z = [v[i] for c, v in g if v[i]["fall"] == flag]
                gaps = [x["gap23"] for x in z if x["gap23"] is not None]
                out.append(
                    {
                        "group": k,
                        "actor": name,
                        "fall": flag,
                        "n": len(z),
                        "machines": len({c[0] for c, v in g if v[i]["fall"] == flag}),
                        "pre": median([x["progress"] for x in z]),
                        "abs_yaw400": median([abs(x["yaw400"]) for x in z]),
                        "switches": len(gaps),
                        "gap_ms": median(gaps),
                        "valid_600": sum(x["rate"] is not None for x in z),
                        "rate": median([x["rate"] for x in z if x["rate"] is not None]),
                        "slip_mm": median(
                            [x["loaded"] for x in z if x["loaded"] is not None]
                        ),
                    }
                )
    writecsv(path / "strata.csv", out)


def main(study=None):
    """Rebuild published tables by default. A worker count requests data collection."""
    parser = argparse.ArgumentParser(description=__doc__)
    if study is None:
        parser.add_argument(
            "study", nargs="?", choices=("all", "extra", "reverse"), default="all"
        )
    else:
        parser.add_argument(
            "workers",
            type=int,
            nargs="?",
            help="Collect missing trials before reporting",
        )
    args = parser.parse_args()
    if not __debug__:
        parser.error("Archive verification requires assertions. Run without -O.")
    workers = getattr(args, "workers", None)
    if workers is not None and workers < 1:
        parser.error("workers must be positive")
    selected = study or args.study
    source = locked()
    for name, collector, build in (("extra", extra, more), ("reverse", reverse, back)):
        if selected in ("all", name):
            if workers is not None:
                collector.run(workers)
            build(source)


if __name__ == "__main__":
    main()
