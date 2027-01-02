"""Run a named V2 reverse/sitstand regression with immutable input snapshots."""
import os

for env in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ[env] = "1"

import argparse
from concurrent.futures import ProcessPoolExecutor
import gzip
import hashlib
import multiprocessing as mp
from pathlib import Path
import platform
import re
import subprocess
import time

import mujoco
import numpy as np

from .audit import dump, load, require, sha, summarize, verify
from .harness import OUT, Harness, bridge_source, q09_monitor, schedule
from sim import native

ROOT = native.ROOT
FILES = (
    "v2/regress/run.py", "v2/regress/harness.py", "v2/regress/audit.py",
    "sim/native.py", "sim/frozen_env.py", "sim/physics.json", "sim/uv.lock",
    "experiment01/engine.c", "experiment01/score.py", "experiment01/revision.py",
    "terrain/reference.py", "terrain/bench.py", "terrain/contact.py",
    "rise/lab.py", "rise/rise.c", "rise/run.py", "reverse/run.py", "reverse/lab.py",
    "policies/night01_main/controller.c", "policies/night01_main/constants.bin", "assets.lock.json",
)


def hashes():
    return {path: sha((ROOT / path).read_bytes()) for path in FILES}


def init(candidate, knobs):
    global harness
    harness = Harness(candidate, knobs)


def job(case):
    return [harness.run(case, actor)[0] for actor in ("code", "candidate")]


def inputs(a):
    require(bool(a.source) == bool(a.knobs), "supply both --source and --knobs")
    candidate = a.source.read_text(encoding="utf8") if a.source else q09_monitor()
    actor = "candidate" if a.source else "monitor"
    gains = load(a.knobs.read_bytes()) if a.knobs else [0.] * 12
    if isinstance(gains, dict):
        require(len(gains) == 1, "expected exactly one candidate")
        actor, gains = next(iter(gains.items()))
    require(isinstance(gains, list) and len(gains) == 12 and
            all(type(v) in (float, int) and np.isfinite(v) for v in gains), "expected 12 finite doubles")
    require(re.fullmatch(r"[a-zA-Z0-9_-]+", a.name), "bad batch name")
    require(1 <= a.workers <= 16, "workers must be 1..16")
    cases = list(schedule(a.start, a.count, a.panel))
    freeze = None
    if a.frozen:
        raw = (ROOT / "v2/final/freeze.json").read_bytes()
        frozen = load(raw)
        require(a.name == "final" and a.count == 32 and a.source and
                a.start == 9783000 and a.panel == "full" and
                frozen["protocol"] == sha((ROOT / "v2/PROTOCOL.md").read_bytes()) and
                frozen["actor"] == actor and
                frozen["source"] == sha(candidate.encode()) and frozen["knobs"] == gains,
                "incorrect frozen source, parameters or regression suite")
        actor, freeze = frozen["actor"], sha(raw)
    else:
        require(all(9610000 <= x[1] < 9670000 for x in cases), "development machines only")
    require(cases and len(set(cases)) == len(cases), "empty or duplicate cases")
    return candidate, actor, gains, cases, freeze


def execute(a):
    candidate, actor, knobs, cases, freeze = inputs(a)
    native.verify()
    require(Path.cwd().resolve() == ROOT, "run from the repository root")
    folder = OUT / a.name
    folder.mkdir(exist_ok=False, parents=True)
    stamp = time.time()
    manifest = dict(
        batch=a.name, version=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        stage="frozen" if freeze else "development", freeze_sha256=freeze,
        start=stamp, platform=[platform.system(), platform.machine(), platform.python_version(),
                               np.__version__, mujoco.__version__],
        controller=sha(candidate.encode()), bridge=sha(bridge_source().encode()), actor=actor,
        monitor=not a.source, knobs=knobs, workers=a.workers, source=hashes(),
        first_seed=a.start, count=a.count, panel=a.panel, cases=cases,
    )
    (folder / "design.json").write_bytes(dump(manifest))
    (folder / "source.c").write_bytes(candidate.encode())
    (folder / "knobs.json").write_bytes(dump(knobs))
    digest = hashlib.sha256()
    with (
        (folder / "stats.jsonl.gz").open("xb") as out,
        gzip.GzipFile(fileobj=out, filename="", mode="wb", compresslevel=5, mtime=0) as f,
        ProcessPoolExecutor(a.workers, mp_context=mp.get_context("spawn"),
                            initializer=init, initargs=(candidate, knobs)) as pool,
    ):
        for n, rows in enumerate(pool.map(job, cases, chunksize=2), 1):
            for row in rows:
                data = dump(row)
                digest.update(data)
                f.write(data)
            if n % 128 == 0:
                print(f"{a.name} {n}/{len(cases)} pairs, {time.time()-stamp:.2f}s", flush=True)
                f.flush()
    require(hashes() == manifest["source"], "harness changed during trial")
    summary, check = summarize(folder, manifest)
    require(digest.hexdigest() == check, "file changed")
    (folder / "summary.json").write_bytes(dump(summary))
    end = dict(
        episodes=2 * len(cases), elapsed_s=time.time() - stamp, sha256=check,
        gzip_sha256=sha((folder / "stats.jsonl.gz").read_bytes()),
        design_sha256=sha(dump(manifest)), summary_sha256=sha(dump(summary)),
        pass_regression=summary["pass_regression"],
    )
    (folder / "complete.json").write_bytes(dump(end))
    verify(folder)
    print(folder, end, summary["totals"], summary["new_causes"], summary["completion_declined"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, help="trusted V2 C translation unit providing tune and adaptive")
    parser.add_argument("--knobs", type=Path, help="JSON array of 12 doubles or single named array")
    parser.add_argument("--name", required=True)
    parser.add_argument("--start", type=int, required=True)
    parser.add_argument("--count", type=int, default=32)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--panel", choices=("full", "reverse", "rise", "smoke"), default="full")
    parser.add_argument("--frozen", action="store_true")
    execute(parser.parse_args())


if __name__ == "__main__":
    main()
