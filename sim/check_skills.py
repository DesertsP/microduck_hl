"""Recompute standalone skill and four-way recovery regression records."""

import argparse
import sys
import time
from concurrent.futures import ProcessPoolExecutor

from .__main__ import _load_bundle, evaluate, passed, reference, references, task_name
from .rollouts.skills import MODES, RISES, SKILLS, WORLDS
from .session import Night01Session

# Known failures additionally verified in both quick (24) and extended (148) suites.
FAILURES = {
    "r017938",
    "r020238",
    "r021078",
    "r021800",
    "r022532",
    "r023297",
    "r024153",
    "r027356",
    "r027965",
    "r028866",
    "r029696",
}


def select(cases, scope):
    chosen = {}
    groups = set()
    for c in cases:
        if c["task"] not in ("skill", "recovery"):
            continue
        name = task_name(c)
        if (
            name not in (*SKILLS, *RISES)
            or c["world"] not in WORLDS
            or c["family"] != c["seed"] % 4
            or (name in RISES and c["mode"] not in MODES)
        ):
            raise RuntimeError(c["id"] + " cannot be simulated")
        group = (name, c["world"], c["mode"])
        first = group not in groups
        groups.add(group)
        basic = c["world"] == "nominal" and c["mode"] in (None, "floor")
        if c["id"] in FAILURES or (first and (scope == "extended" or basic)):
            chosen[c["id"]] = c
    if len(groups) != 137 or len(chosen) != {"quick": 24, "extended": 148}[scope]:
        raise RuntimeError("Incomplete selection")
    return chosen


def start():
    global session
    session = Night01Session()


def run(case):
    r = evaluate(session, case)["code"]
    return {k: v for k, v in r.items() if k not in ("in", "out", "violations", "phase_peak")}


def nominal():
    import numpy as np

    s = Night01Session()
    first = None
    for name in (*SKILLS, *RISES, SKILLS[0]):
        case = dict(
            task="skill" if name in SKILLS else "recovery",
            world="nominal",
            command=RISES.get(name, name),
            seed=0,
            family=0,
            mode="floor" if name in RISES else None,
        )
        poses = []
        r = evaluate(s, case, poses)["code"]
        (q,) = poses
        n = r["ticks"]
        if (
            q.shape != (n + 1, s.skills.model.nq)
            or not np.isfinite(q).all()
            or np.ptp(q[:, 7:35], axis=0).max() < 0.01
        ):
            raise RuntimeError("Invalid preview " + name)
        if name.startswith("kick_") and not np.array_equal(
            q[1:, 35:38], s.skills.arena.trace[:n, :3]
        ):
            raise RuntimeError("Ball trajectory mismatch")
        if first is None:
            first = r
        elif name == SKILLS[0]:
            if first != r:
                raise RuntimeError("A previous run changed the next reset")
            break
        print("nominal", name, n, "pass" if passed(r) else "fail", flush=True)
    if "onnxruntime" in sys.modules:
        raise RuntimeError("Unexpected neural runtime import")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument(
        "--extended",
        action="store_true",
        help="Run all 148 skill/world and recovery/side/mode cases (default: 24 quick cases)",
    )
    cli.add_argument("--jobs", type=int, default=1, help="Independent worker processes")
    cli.add_argument(
        "--exact", action="store_true", help="Require trajectory and shared metrics to match"
    )
    args = cli.parse_args()
    if args.jobs < 1:
        cli.error("--jobs must be positive")
    scope = "extended" if args.extended else "quick"
    bundle = _load_bundle()
    cases = select([bundle["cases"][cid] for cid in bundle["action_ids"]], scope)
    nominal()
    began = time.monotonic()
    rows = {}
    with ProcessPoolExecutor(max_workers=args.jobs, initializer=start) as pool:
        results = pool.map(run, cases.values(), chunksize=1)
        for key, r in zip(cases, results, strict=True):
            rows[key] = r
            if len(rows) % 1024 == 0:
                print(len(rows), "/", len(cases), round(time.monotonic() - began, 1), "s", flush=True)

    refs = references(rows, ("code",))
    counts = {k: [0, 0, 0, 0] for k in (*SKILLS, *RISES)}
    mismatches = 0
    for key, r in rows.items():
        ref = refs[key, "code"]
        status = reference(r, ref)
        exact = status["same_trajectory"]
        ok = status["same_verdict"]
        metrics = all(r[k] == ref[k] for k in r if k in ref)
        col = counts[task_name(cases[key])]
        col[0] += 1
        col[1] += ok
        col[2] += exact
        col[3] += metrics
        if not ok or (args.exact and not (exact and metrics)):
            if mismatches < 15:
                print("mismatch", key, [k for k in r if k in ref and r[k] != ref[k]])
            mismatches += 1
    print("task / runs / verdicts / trajectories / shared metrics")
    for name, values in counts.items():
        print(name, *values)
    n, ok, exact, metrics = map(sum, zip(*counts.values(), strict=True))
    print("total", n, ok, exact, metrics)
    return int(ok != n or (args.exact and mismatches != 0))


if __name__ == "__main__":
    raise SystemExit(main())
