"""Fixed control, development-only paired delay and filter replication.

This module does not take a path to a policy, a pressure setting or an
evaluation seed. It runs the fixed matrix only, outside the final split.
"""
import os
for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import argparse
from concurrent.futures import ProcessPoolExecutor
import gzip
import hashlib
import itertools
import json
import multiprocessing as mp
from pathlib import Path
import subprocess
import time
import numpy as np

from terrain import bench
from v2 import check, trial
from v2.check import require, digest
from v2.reversal import candidate, diagnose, run

HERE = Path(__file__).resolve().parent
V2 = HERE.parent
START, COUNT = 9657000, 128
MATRIX = {
    # IMU extra ms, execution ms, supply, 3-point median, skip t250
    "raw15": (0, 15, "native", False, False),
    "raw30": (0, 30, "native", False, False),
    "lag15": (20, 15, "native", False, False),
    "lag30": (20, 30, "native", False, False),
    "med15": (0, 15, "native", True, False),
    "med30": (0, 30, "native", True, False),
    "lag30_drop": (20, 30, "native", False, True),
    "med30_drop": (0, 30, "native", True, True),
    "lag30_low": (20, 30, "low", False, False),
    "lag30_sag": (20, 30, "sag", False, False),
    "lag30_both": (20, 30, "both", False, False),
    "med30_both": (0, 30, "both", True, False),
    "med30_both_drop": (0, 30, "both", True, True),
}
COMMANDS = ("short14", "short30")


def groups(smoke):
    seeds = [START - 1] if smoke else range(START, START + COUNT)
    return itertools.product(seeds, trial.KINDS, COMMANDS)


def identity():
    f = json.loads((V2/"final/freeze.json").read_bytes())
    source = (V2/"final/source.c").read_bytes()
    require(f["actor"] == "S29H" and f["source"] == digest(source) and
            f["protocol"] == digest((V2/"PROTOCOL.md").read_bytes()) and
            json.loads((V2/"final/knobs.json").read_bytes()) == {f["actor"]: f["knobs"]}, "freeze")
    return f, source.decode("utf8")


def init():
    global lab, probe, direct, adapt, environment
    frozen, source = identity()
    environment = run.engines(run.instrument())
    lab, probe = environment.__enter__()
    direct = probe.lab.run
    candidate.install(probe, source, frozen["knobs"])
    adapt = probe.lab.run


def rollout(cfg, profile, policy, base, prefixes):
    probe.lab.run = direct if policy == "code" else adapt
    row, trace = probe.measured(cfg)
    require(row["actor"] == ("code" if policy == "code" else "adaptive"), "dispatch")
    row.update(actor=policy, profile=profile)
    # The earlier probe computes raw readings and end-of-frame motion. No
    # physical measurements below are given to the controller.
    require(tuple(row[k] for k in run.FIELDS) == cfg, "conditions")
    b = base if base is not None else row
    block = candidate.validate(cfg, b, row, policy, trace, prefixes)
    diag = diagnose.detail(row, block)
    row.update({key: bool(diag[key]) for key in ("late10_fall", "sensor_reverse", "steady")})
    row["post_hash"] = digest(np.ascontiguousarray(trace, dtype="<f8").tobytes())
    return row, trace


def worker(group):
    buffers = {"code": {}, "S29H": {}}
    results = []
    # Capture crossing from exactly the same 96-column simulator output.
    original = trial.base_score
    def score(y, mode, segments, x, aux, events):
        r = original(y, mode, segments, x, aux, events)
        r.update(trial.crossing(y, aux, group[1]))
        if "ordered" in r:
            r["cross_complete"] = bool(r["success"] and r["ordered"] and r["after_steps"] and r["ended_across"])
        return r
    bench.runscore = score
    for profile, spec in MATRIX.items():
        cfg = group + spec
        old, x = rollout(cfg, profile, "code", None, buffers["code"])
        new, y = rollout(cfg, profile, "S29H", old, buffers["S29H"])
        same = old["trajectory"] == new["trajectory"]
        require(not same or np.array_equal(x, y), "equal trace mismatch")
        block = bytearray()
        # Only retain raw t249+ telemetry on differences and a fixed subset of
        # identical outcomes. All scores, flags, and hashes remain available.
        keep = not same or group[0] % 32 == 0
        for row, trace in ((old, x), (new, y)):
            row["kept"] = keep
            if keep:
                block.extend(np.ascontiguousarray(trace, dtype="<f8").tobytes())
        results.append((run.dumps(old) + run.dumps(new), bytes(block)))
    return results


def run_batch(smoke=False, workers=10):
    f, _ = identity()
    env = candidate.environment()
    # Initialize the shared, versioned DLL cache serially.
    init()
    path = trial.OUT / ("interaction_probe" if smoke else "interaction128")
    path.mkdir(exist_ok=False)
    planned = list(groups(smoke))
    start = time.time()
    version = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    design = dict(stage="postfreeze_development_only", smoke=smoke, workers=workers,
                  jobs=planned, matrix=list(MATRIX.items()), start=start, git_at_manifest=version,
                  source=f["source"], knobs=f["knobs"], baseline=env["q09"], engine=env["engine"],
                  script=digest(Path(__file__).read_bytes()), platform=env["platform"],
                  sealed_environment=env["base_design"], local=env["local"],
                  trial=digest(Path(trial.__file__).read_bytes()), columns=run.COLUMNS)
    trial.put(path/"design.json", design)
    n = 0
    h1, h2 = hashlib.sha256(), hashlib.sha256()
    with (path/"stats.jsonl").open("xb") as stats, (path/"post.bin").open("xb") as post:
        with ProcessPoolExecutor(max_workers=workers, mp_context=mp.get_context("spawn"),
                                 initializer=init) as pool:
            for i, batch in enumerate(pool.map(worker, planned), 1):
                for records, trace in batch:
                    n += 2
                    stats.write(records)
                    h1.update(records)
                    post.write(trace)
                    h2.update(trace)
                if i % 64 == 0 or i == len(planned):
                    stats.flush()
                    print(i, "/", len(planned), "groups", n, "rollouts", round(time.time()-start, 1), flush=True)
    require(n == len(planned)*len(MATRIX)*2, "missing results")
    trial.put(path/"complete.json", dict(episodes=n, elapsed_s=time.time()-start,
              design_sha256=digest((path/"design.json").read_bytes()),
              stats_sha256=h1.hexdigest(), post_sha256=h2.hexdigest()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args()
    run_batch(args.smoke, args.workers)
