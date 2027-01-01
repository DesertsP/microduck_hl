"""Extract whitelisted A/B development records. No simulator, no policy execution."""
import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
V2 = HERE.parents[1]
RUN = V2.parent / "runs" / "v2"
DATA = HERE / "screen.json.gz"
FIELDS = ("hard", "errors", "slip_mm", "jump", "refused", "stop_mm", "power_proxy",
          "dx", "steps", "cross_complete")
# No directory scan or runtime-supplied paths. No other evaluations are inputs.
CASES = {
    "A05": ("l15", "a05"),
    "A17": ("c03", "a17 a18"),
    "N31": ("d0.44", "n31"),
    "N33": ("h0.025", "n33"),
    "N36": ("w0.33_0.62", "n36"),
    "B37": ("g0.85_0.044", "b37 n37"),
    "B38": ("z0.72_0.45", "b38 x38 n38 p38"),
    "B41": ("B41", "b41 x41 n41 p41 y41 e41"),
    "B42": ("B42", "b42 x42 n42 p42 y42 e42"),
}
BASE = {
    "baseline": RUN.parent / "terrain" / "v2train",
    "x01": RUN / "a" / "x01",
    "bx_cache": RUN / "b" / "bx",
    "by_cache": RUN / "b" / "by",
    **{s: RUN / s for s in ("bank_novel", "bank_pressure", "bank_endurance")},
}


def require(cond, msg):
    if not cond:
        raise ValueError(msg)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def key(r):
    k = tuple(r[f] for f in ("seed", "task", "kind", "stress"))
    require(9610000 <= k[0] < 9670000, "development only")
    require(r["success"] is (not (r["hard"] or r["errors"])), k)
    require(r["fall"] is ("fall" in r["hard"]), k)
    require((r["slip_mm"] > 50) == ("slide" in r["hard"]), k)
    require(r["refused"] is ("invalid" in r["hard"]), k)
    require(len(bytes.fromhex(r["trajectory"])) == 32, k)
    return k


def rows(path, digest, actor):
    payload = (path / "stats.jsonl").read_bytes()
    require(sha(payload) == digest, path)
    bykey = {}
    for line in payload.splitlines():
        r = json.loads(line)
        if r["actor"] == actor:
            k = key(r)
            require(k not in bykey, k)
            bykey[k] = r
    return bykey


def compact(r):
    return [r.get(f) for f in FIELDS]


def extract():
    arch = V2 / "a/evidence"
    bdir = V2 / "b/evidence"
    batches = {}
    base = {}
    baseline = {}
    fp = {}
    for route in ("a", "b"):
        with (V2 / route / "index.csv").open(encoding="utf-8-sig") as f:
            for entry in csv.DictReader(f):
                fp[entry["batch"]] = entry["stats_sha256"]
    for label, folder in BASE.items():
        digest = fp["x01"] if label == "x01" else read(folder / "complete.json")["sha256"]
        r = base[label] = rows(folder, digest, "code")
        baseline[label] = dict(sha256=digest, scores=[[*k, *compact(r[k])] for k in sorted(r)])

    for version, (actor, labels) in CASES.items():
        source = knobs = None
        for label in labels.split():
            a = label.startswith("a")
            folder = RUN / ("a" if a else "b") / label
            if a:
                d = read(arch / (label + ".json"))
                cohort = dict(train="baseline", x01="x01")[d["baseline"]]
                source_key = d["audit"][6]
                c = folder / "controller.c.gz"
                require(fp[label] == d["audit"][12], label)
                expected = sum(v["n"] for v in d["results"][actor].values())
                fresh = d["added_hard"][actor]
            else:
                d = read(bdir / label / "design.json")
                cohort = d["baseline"]
                require(d["baseline_hash"] == baseline[cohort]["sha256"], label)
                require(not d["match"] and not d["full"], label)
                source_key = d["source"]
                c = bdir / "programs" / (source_key[:16] + ".c.gz")
                end = read(bdir / label / "complete.json")
                require(fp[label] == end["sha256"] and end["total_cases"] == len(base[cohort]), label)
                info = json.loads(gzip.decompress((bdir / label / "counts.json.gz").read_bytes()))
                expected = info["counts"].get(actor, {}).get("all", {}).get("n", 0)
                fresh = info["newhard"].get(actor, [])
            raw = gzip.decompress(c.read_bytes())
            require(sha(raw) == source_key and b"API int adaptive(" in raw and b"API void tune(" in raw, label)
            require(source is None or source == source_key, "mixed programs")
            require(knobs is None or knobs == d["variants"][actor], "mixed variants")
            source, knobs = source_key, d["variants"][actor]
            require(len(knobs) == 12, label)
            obs = rows(folder, fp[label], actor)
            require(len(obs) == expected, label)
            candidates = []
            failures = {}
            for k, r in sorted(obs.items()):
                old = base[cohort][k]
                require(all(old[f] == r[f] for f in ("family", "imu", "lag", "surface")), k)
                require(all(old[f] == r[f] for f in ("voltage", "drop_coeff", "weak", "total_mass")
                            if f in old and f in r), k)
                same = old["trajectory"] == r["trajectory"]
                require(not same or compact(old) == compact(r), k)
                candidates.append([*k, same, *compact(r)])
                delta = set(r["hard"]) - set(old["hard"])
                if delta:
                    failures[k] = sorted(delta)
            require(failures == {tuple(t[:4]): sorted(t[4]) for t in fresh}, label)
            batches[label] = dict(actor=actor, source=source, knobs=knobs, cohort=cohort,
                                  sha256=fp[label], reruns=candidates)
            print(label, actor, len(candidates), "rows")
    return dict(fields=FIELDS, base=baseline, batches=batches)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="create the snapshot, never overwrite")
    value = parser.parse_args()
    raw = json.dumps(extract(), separators=(",", ":"), allow_nan=False).encode()
    if value.write:
        with DATA.open("xb") as out:
            out.write(gzip.compress(raw, compresslevel=6, mtime=0))
    else:
        require(gzip.decompress(DATA.read_bytes()) == raw, "snapshot mismatch")
    print("uncompressed SHA-256", sha(raw))
