"""Compare raw vs persistent stop warnings on unchanged telemetry, no rollout."""

from argparse import ArgumentParser
from collections import defaultdict
import csv
import ctypes as ct
import gzip
from io import StringIO
import json
from pathlib import Path

import numpy as np
from terrain import bench
from v2.scan import data, sliced
from .audit import table
from .replay import cached, local_build, read
from .source import HERE, RUNS, require, sha, stop, tag


def library():
    source = "#include <math.h>\n" + (HERE / "guard.h").read_text(encoding="utf8") + """
#ifdef _WIN32
__declspec(dllexport)
#endif
void read_warnings(const double *o, unsigned char *flags, int n) {
    unsigned history = 0;
    for (int t=0; t<n; ++t) {
        int state = slip_stop_warning(&history, o+t*51, 1);
        flags[t] = 2 * state + history;
    }
}
"""
    with local_build():
        lib = ct.CDLL(str(bench.compile_text("slip_warning", source)))
    lib.read_warnings.argtypes = (ct.c_void_p, ct.c_void_p, ct.c_int)
    lib.read_warnings.restype = None
    return lib


def monitor(lib, o):
    o = np.ascontiguousarray(o, dtype=np.float64)
    require(o.shape == (len(o), 51), "width")
    flags = np.empty(len(o), dtype=np.uint8)
    lib.read_warnings(o.ctypes.data, flags.ctypes.data, len(o))
    hit = (flags & 1) > 0
    expected = np.r_[False, hit[1:] & hit[:-1]][:len(o)]
    require(np.array_equal((flags & 2) > 0, expected), "persistence")
    return hit


def rows(src, name, digest):
    raw = (src / name).read_bytes()
    require(sha(raw) == digest, "broken source table")
    if name.endswith(".gz"):
        raw = gzip.decompress(raw)
    return csv.DictReader(StringIO(raw.decode("utf8")))


def mask(times, h, width):
    if not len(times):
        return times
    observed = np.convolve(h, np.ones(width, dtype=int), mode="full")[:len(h)]
    return times[observed == width]


def baselines(lib):
    episodes, x = data()
    require(len(episodes) == 16800 and all(9610000 <= a["seed"] < 9650000 for a in episodes), "scope")
    origin = HERE / "shadow"
    meta = json.loads((origin / "manifest.json").read_bytes())
    require(meta["inputs"]["scan/design.json"] == sha((RUNS / "scan/design.json").read_bytes()), "scan")
    previous = {r["case"]: r for r in rows(origin, "q09.csv.gz", meta["output"]["q09.csv.gz"])}
    for a in episodes:
        s = stop(a)
        obs = sliced(a, x)[s:, :51]
        h = monitor(lib, obs)
        t = np.arange(len(h)) + s
        old = previous[tag(a)]
        require(int(old["joint"]) == int(h.sum()), "q09 warning mismatch")
        first10 = a["first10"]
        record = dict(case=tag(a), kind=a["kind"], passed=a["success"], fall=a["fall"],
                      slide="slide" in a["hard"], exposed=len(h) > 0, frames=len(h), first10=first10)
        for width in (1, 2, 3):
            fired = mask(t, h, width)
            before = first10 - fired[0] if len(fired) and first10 is not None else None
            record["first_" + str(width)] = fired[0] if len(fired) else None
            record["frames_" + str(width)] = len(fired)
            record["lead10_" + str(width)] = before
            record["lead_end_" + str(width)] = a["ticks"] - 1 - fired[0] if len(fired) else None
        yield record


def candidate(lib):
    origin = HERE / "results"
    hashes = json.loads((origin / "manifest.json").read_bytes())["hashes"]
    signals = defaultdict(list)
    for v in rows(origin, "signals.csv.gz", hashes["signals.csv.gz"]):
        signals[v["actor"], v["case"]].append(v)
    for r in rows(origin, "events.csv", hashes["events.csv"]):
        t0 = int(r["first"])
        a = dict(trajectory=r["trajectory"], refused=int(r["refused"]), ticks=int(r["ticks"]))
        y, _ = read(cached(a), a)
        # Only straight/turn/stick and long tasks, with vx > 0 whenever moving.
        # vy and w are irrelevant to this guard outside the exactly zero stop.
        o = np.zeros((len(y)-t0, 51))
        o[:, :34] = y[t0:, 16:50]
        o[:, 34:48] = y[t0-1:-1, 50:64]
        o[:, 48] = y[t0:, 94]
        valid = monitor(lib, o)
        window = signals[r["actor"], r["case"]]
        t = np.arange(t0, len(y))
        require(np.array_equal(t, [int(i["t"]) for i in window]), "length")
        for bit, signal in ((1, "joint"), (2, "foot")):
            h = np.array([v["zero"] == "1" and bool(int(v["bits"]) & bit) for v in window])
            if signal == "joint":
                require(np.array_equal(h, valid), "C warning mismatch")
            for width in (1, 2, 3):
                active = mask(t, h, width)
                near = ahead = lead = None
                if r["first50"]:
                    entry = int(r["load_start"])
                    near = bool(np.any((active >= entry-5) & (active <= entry-2)))
                    ahead = bool(np.any(active <= int(r["first50"])-2))
                    lead = int(r["first50"])-active[0] if len(active) else None
                yield dict(case=r["case"], seed=int(r["seed"]), actor=r["actor"], group=r["group"],
                           batch=r["batch"], decision_phase=r["decision_phase"], fall=int(r["fall"]),
                           signal=signal, width=width, first_alarm=active[0] if len(active) else None,
                           fired=len(active), before50=ahead, lead50=lead, near_landing=near)


def summary(items):
    groups = defaultdict(list)
    for r in items:
        actor = r["actor"]
        if r["batch"] == "gate13":
            labels = ["gate13"]
        else:
            labels = [actor+"_"+r["group"]]
            if actor == "g22":
                if r["decision_phase"] == "stop":
                    labels.append("g22_stop_"+r["group"])
                if r["group"] == "new_slide":
                    labels.append("g22_new_fell" if r["fall"] else "g22_new_no_fall")
                    labels.append("g22_new_first192" if r["seed"] < 9640192 else "g22_new_last192")
        for layer in labels:
            groups[layer, r["signal"], r["width"]].append(r)
    for (layer, signal, width), rs in groups.items():
        positive = rs[0]["before50"] is not None
        yield dict(layer=layer, signal=signal, consecutive=width, n=len(rs),
                   machines=len({r["seed"] for r in rs}), any_alarm=sum(bool(r["fired"]) for r in rs),
                   alarm_frames=sum(r["fired"] for r in rs),
                   before50=sum(r["before50"] for r in rs) if positive else None,
                   before_landing=sum(r["near_landing"] for r in rs) if positive else None)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    require(args.check or not args.out.exists(), "fresh folder required")
    lib = library()
    base = list(baselines(lib))
    candidates = list(candidate(lib))
    summary_rows = list(summary(candidates))
    raw = {"q09.csv.gz": table(base, True), "candidate.csv.gz": table(candidates, True),
           "counts.csv": table(summary_rows, False)}
    manifest = {"input": {f: sha((HERE / f).read_bytes()) for f in
                          ("guard.h", "results/manifest.json", "shadow/manifest.json")},
                "output": {k: sha(v) for k, v in raw.items()}}
    raw["manifest.json"] = (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode()
    if not args.check:
        args.out.mkdir(parents=True, exist_ok=False)
    for name, data in raw.items():
        target = args.out / name
        if args.check:
            require(target.read_bytes() == data, "mismatch: " + name)
        else:
            with target.open("xb") as f:
                f.write(data)
    print("checked C flags", len(base), "q09,", len(candidates)//6, "candidate")
