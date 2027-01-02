"""One additional controller on the sealed reversal grid. No q09 rollouts.

Run:   python -m v2.reversal.candidate --source C --knobs JSON --out NEW_FOLDER
Audit: python -m v2.reversal.candidate --check FOLDER
"""
import argparse
import ctypes as ct
from datetime import datetime, timezone
import gzip
import hashlib
import json
from pathlib import Path
import re
import time

import numpy as np

from sim import native
from terrain import bench, gate
from v2 import check

from . import run
from .diagnose import COLUMNS, FIELDS, HERE, encoded, read, require, sha
from .candidate_summary import products

BASE = HERE / "evidence"
STAGE = "development_reversal_extension"
SEALED = ("source.c", "knobs.json", "design.json", "stats.jsonl.gz", "post.bin.gz")
CONDITIONS = (*FIELDS, "family", "surface", "stress", "config_sha256", "native_lag", "native_imu",
              "native_V", "native_drop", "vel_lag_ms", "voltage", "drop")
LOCAL_FILES = ("v2/reversal/candidate.py", "v2/reversal/candidate_summary.py",
               "v2/reversal/diagnose.py", "terrain/reference.py", "terrain/gate.py", "v2/check.py")


def load(raw):
    return json.loads(raw, object_pairs_hook=gate.unique)


def variants(raw):
    obj = load(raw)
    require(type(obj) is dict and len(obj) == 1, "expected a single actor-to-gains dictionary")
    name, gains = next(iter(obj.items()))
    require(re.fullmatch("[a-zA-Z0-9_-]+", name) and name not in {"code", "export", "execution"},
            "bad or reserved actor")
    require(type(gains) is list and len(gains) == 12 and all(map(gate.number, gains)),
            "expected exactly 12 finite numeric gains")
    return name, gains


def platform():
    return [native.platform.system(), native.platform.python_version(), np.__version__, native.mj.__version__]


def environment():
    """Reject changes to physics, scorer or candidate hooks before executing any policy."""
    design = load((BASE / "design.json").read_bytes())
    require(design["platform"] == platform(), "platform mismatch with sealed q09")
    require(design["files"] == {k: sha((run.ROOT / k).read_bytes()) for k in design["files"]},
            "q09 code or evaluator changed")
    require(design["q09"] == native.verify()[1]["sha256"], "q09 build mismatch")
    require(bench.reference.profile("adaptive") == bench.reference.profile("code") == "export",
            "changed profile")
    require(sha(bench.source().encode()) == design["original_sha256"] and
            sha(run.instrument().encode()) == design["source_sha256"], "engine mismatch")
    require(design["jobs"] == [list(k) for k in run.grid()] and len(design["jobs"]) == 1152 and
            tuple(design["columns"]) == COLUMNS and tuple(design["fields"]) == FIELDS, "grid changed")
    return dict(stage=STAGE, workers=1, platform=platform(), q09=design["q09"],
                base_complete=sha((BASE / "complete.json").read_bytes()),
                base_design=sha((BASE / "design.json").read_bytes()),
                engine=design["source_sha256"], count=1152,
                local={f: sha((run.ROOT / f).read_bytes()) for f in LOCAL_FILES})


def install(probe, source, gains):
    """Only redirect the probe's policy and gains. Bench.run still owns scoring and reset."""
    lab = probe.lab
    lab.ctrl = ct.CDLL(str(bench.compile_text("reversal_candidate", source)))
    lab.ctrl.tune.argtypes = [ct.c_void_p]
    lab.ctrl.tune.restype = None
    lab.policies["adaptive"] = lab.ctrl.adaptive
    original = lab.run

    def use_candidate(seed, task, kind, *, actor, trace):
        require(actor == "code" and trace is True, "unexpected instrumentation call")
        row, y, aux = original(seed, task, kind, actor="adaptive", knobs=gains, trace=True)
        require(row["actor"] == "adaptive" and y.shape == (row["ticks"]+int(row["refused"]), 96)
                and sha(y.tobytes()) == row["trajectory"], "inconsistent 96-column trace")
        return row, y, aux

    lab.run = use_candidate


def validate(k, base, r, actor, telemetry, prefixes):
    """Check pairing, all observable windows and the candidate's own t250 missing-read control."""
    gate.validate(r, k)
    require(base["actor"] == "code" and r["actor"] == actor and tuple(r[f] for f in FIELDS) == k,
            f"actor or order mismatch {k}")
    require(all(base[f] == r[f] for f in CONDITIONS), f"machine/terrain/power mismatch {k}")
    require(r["refused"] == ("invalid" in r["hard"]), f"invalid refusal flag {k}")
    require(0 < r["ticks"] <= 350 and r["substeps"] == 4*r["ticks"] and
            0 <= r["clamped"] <= r["substeps"] and r["voltage_min"] >= 7., f"physics clock {k}")
    if r["trajectory"] == base["trajectory"]:
        require(all(base[f] == r[f] for f in gate.SCORED), f"grade changed for equal trace {k}")
    require(re.fullmatch("[a-f0-9]{64}", r["prefix250"]), "bad pre-stop digest")
    require(r["drops"] == int(r["hold"] and r["ticks"] > 250) and
            r["hold_frame"] == (250 if r["drops"] else None), f"drop count {k}")
    if r["hold"]:
        require(prefixes[k[:-1] + (False,)] == r["prefix250"], f"pre-drop trajectory changed {k}")
    prefixes[k] = r["prefix250"]
    expected = np.arange(249, r["ticks"])
    require(telemetry.shape == (len(expected), len(COLUMNS)) and np.isfinite(telemetry).all(),
            f"incomplete stop telemetry {k}")
    block = dict(zip(COLUMNS, telemetry.T, strict=True))
    require(np.array_equal(block["t"], expected) and
            np.array_equal(block["read"], expected != (250 if r["hold"] else -1)), f"wrong timeline {k}")
    return block


def unpack(base, actor, records, trace_bytes):
    out = {}
    offset = 0
    prefixes = {}
    frames = np.frombuffer(trace_bytes, dtype="<f8").reshape(-1, len(COLUMNS))
    for k, line in zip(base, records.splitlines(), strict=True):
        r = load(line)
        size = max(0, r["ticks"]-249)
        block = validate(k, base[k][0], r, actor, frames[offset:offset+size], prefixes)
        if r["trajectory"] == base[k][0]["trajectory"]:
            require(all(np.array_equal(block[f], base[k][1][f]) for f in COLUMNS),
                    f"telemetry changed for equal trace {k}")
        offset += size
        out[k] = (r, block)
    require(len(out) == 1152 and offset == len(frames), "wrong data length")
    return out


def write(path, raw):
    with path.open("xb") as f:
        f.write(raw)


def gather(out, base, actor, source, gains):
    hashes = [hashlib.sha256(), hashlib.sha256()]
    prefixes = {}
    # The context prepares the original lab for compatibility. No rollout runs in it.
    with run.engines(run.instrument()) as (_, probe):
        install(probe, source, gains)
        with ((out/"stats.jsonl.gz").open("xb") as d1, (out/"post.bin.gz").open("xb") as d2,
              gzip.GzipFile("", "wb", 4, d1, mtime=0) as stats,
              gzip.GzipFile("", "wb", 4, d2, mtime=0) as post):
            for i, k in enumerate(base, 1):
                r, tr = probe.measured(k)
                require(r["actor"] == "adaptive", "candidate did not run")
                r["actor"] = actor
                validate(k, base[k][0], r, actor, tr, prefixes)
                rows = run.dumps(r), np.ascontiguousarray(tr, dtype="<f8").tobytes()
                for digest, stream, chunk in zip(hashes, (stats, post), rows, strict=True):
                    digest.update(chunk)
                    stream.write(chunk)
                if not i % 96:
                    print(f"{i}/{len(base)}", flush=True)
    return [h.hexdigest() for h in hashes]


def summarize(out, base, meta, digests):
    design = load((out/"design.json").read_bytes())
    require(all(design[k] == v for k, v in meta.items()), "evaluator or baseline differs from manifest")
    require(sha((out/"source.c").read_bytes()) == design["source_sha256"], "wrong source")
    knobs = (out/"knobs.json").read_bytes()
    actor, gains = variants(knobs)
    require(actor == design["actor"] and gains == design["knobs"] and
            sha(knobs) == design["knobs_sha256"], "wrong candidate parameters")
    raw = [gzip.decompress((out/name).read_bytes()) for name in ("stats.jsonl.gz", "post.bin.gz")]
    require([sha(chunk) for chunk in raw] == digests, "uncompressed digest mismatch")
    paired = unpack(base, actor, *raw)
    groups = {k: {"code": base[k][0], actor: paired[k][0]} for k in base}
    audit = check.audit(groups, actor)
    return products(actor, base, paired, audit), audit


def execute(args):
    out = args.out
    require(not out.exists(), "fresh directory required")
    source = args.source.read_text(encoding="utf8")
    require(len(source.strip()) > 0 and "\0" not in source, "missing or invalid C source")
    actor, gains = variants(args.knobs.read_bytes())
    knobs = encoded({actor: gains})
    base, _ = read()
    meta = environment()
    start = time.perf_counter()
    design = dict(meta, actor=actor, knobs=gains, start=datetime.now(timezone.utc).isoformat(),
                  source_sha256=sha(source.encode()), knobs_sha256=sha(knobs))
    out.mkdir(parents=True, exist_ok=False)
    write(out/"design.json", encoded(design))
    write(out/"source.c", source.encode())
    write(out/"knobs.json", knobs)
    digests = gather(out, base, actor, source, gains)
    require(meta == environment(), "evaluator changed during experiment")
    files, audit = summarize(out, base, meta, digests)
    for name, raw in files.items():
        write(out/name, raw)
    seals = {f: sha((out/f).read_bytes()) for f in (*SEALED, *files)}
    write(out/"complete.json", encoded(dict(sha256=seals, raw=digests, elapsed_s=time.perf_counter()-start,
                                           cases=len(base), protected_gates=audit["protected_gates"])))
    return audit


def verify(out):
    end = load((out/"complete.json").read_bytes())
    base, _ = read()
    files, audit = summarize(out, base, environment(), end["raw"])
    require(len(base) == end["cases"] and end["protected_gates"] == audit["protected_gates"], "tally")
    require(end["sha256"] == {f: sha((out/f).read_bytes()) for f in (*SEALED, *files)}, "file digest")
    for name, raw in files.items():
        require(raw == (out/name).read_bytes(), "recomputed file mismatch " + name)
    return audit


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path)
    p.add_argument("--knobs", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--check", type=Path, help="read only, re-audit a complete output")
    args = p.parse_args()
    if args.check:
        if args.source or args.knobs or args.out:
            p.error("--check takes a folder and cannot be combined with run options")
        audit = verify(args.check)
    else:
        if not (args.source and args.knobs and args.out):
            p.error("supply --source, --knobs and --out together")
        audit = execute(args)
    c = audit["counts"]
    print(audit["actor"], "n", c["n"], "passed", c["base_pass"], "->", c["passed"],
          "falls", c["base_fall"], "->", c["fall"], "new falls/hard", c["new_fall"], c["new_hard"],
          "wood broken", c["protected"], "protected_gates", audit["protected_gates"])
    # A rejection is a valid research result. Exit codes distinguish it from an invalid run.
    return 0 if audit["protected_gates"] else 1


if __name__ == "__main__":
    try:
        status = main()
    except Exception as exc:
        print(f"ERROR {type(exc).__name__} {exc}", flush=True)
        raise SystemExit(2) from exc
    raise SystemExit(status)
