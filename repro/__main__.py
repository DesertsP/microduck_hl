"""Standalone evaluation of the frozen walk policy on newly simulated physics."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path

for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import numpy as np

from experiment01 import revision, score
from .frozen_env import MULTI, SINGLE, assess_motion, generate, inputs
from .native import Runtime, TRIAL

TASKS = ("short", "long", "stand", "cycle", *SINGLE, *MULTI)
ARCHIVE = TRIAL / "checkpoints/formal01"


def archived(name):
    path = f"official01/{name}"
    sha = json.loads((ARCHIVE / "manifest.json").read_bytes())["files"][path]
    data = gzip.decompress((ARCHIVE / "data" / (path + ".gz")).read_bytes())
    if hashlib.sha256(data).hexdigest() != sha:
        raise ValueError(f"Bad archived {name}")
    return data


def archived_case(key):
    cases = json.loads(archived("design.json"))["cases"]
    case = next((c for c in cases if c["id"] == key), None)
    if not case or case["task"] not in ("short", "long", "stand", "cycle", "omni"):
        raise ValueError(f"Expected a walk case, got {key}")
    return case


def evaluate(rt, case, preview=None):
    seed, fam, task = case["seed"], case["family"], case["task"]
    if task == "omni":
        x, segments = generate(seed, case["command"])
    else:
        x, segments = inputs(seed, task, case["vx"], noise=True)
    result = {}
    for label, actor in rt.policies.items():
        profile = "execution" if label == "execution" else "export"
        c = rt.sim.reset(seed, fam, profile)
        def rollout():
            return rt.sim.run(actor, x, rt.params, stopx=10 if task == "long" else 0)

        if preview is None:
            y = rollout()
        else:
            from .viewer import capture
            y, poses = capture(rt.sim, rollout)
            preview.append(poses)
        if not np.isfinite(y).all() or np.any(y[:, 15].astype(int) & 16):
            raise RuntimeError("Invalid policy output or non-finite simulation")
        row = assess_motion(y, segments) if task == "omni" else score.assess(y, task, segments)
        row.update(task=task, ticks=len(y), trajectory=hashlib.sha256(y).hexdigest(),
                   actuator_ms=round(c.lag * 5), imu_ms=round(c.imu_lag * 20),
                   mass_g=round(float(rt.sim.m.body_mass.sum() * 1000), 4))
        result[label] = revision.dual(row) if task == "long" else row
    return result


def references(keys, policies):
    # Stream and authenticate the full log without holding a second copy in RAM.
    target = {(k, p) for k in keys for p in policies}
    hits = {}
    name = "official01/stats.jsonl"
    sha = json.loads((ARCHIVE / "manifest.json").read_bytes())["files"][name]
    h = hashlib.sha256()
    needles = tuple(k.encode() for k in keys)
    with gzip.open(ARCHIVE / "data" / (name + ".gz"), "rb") as f:
        for line in f:
            h.update(line)
            if not any(key in line for key in needles):
                continue
            record = json.loads(line)
            pair = record["schedule"], record["policy"]
            if pair in target:
                if pair in hits:
                    raise ValueError(f"Duplicate reference {pair}")
                hits[pair] = record
    if h.hexdigest() != sha or set(hits) != target:
        raise ValueError("Invalid or incomplete statistics archive")
    return hits


def compare(rows, case):
    expected = references([case["id"]], rows)
    for name, row in rows.items():
        ref = expected[case["id"], name]
        row["reference"] = {
            "same_trajectory": row["trajectory"] == ref["trajectory"],
            "same_verdict": all(row[k] == ref[k] for k in ("success", "hard", "errors")),
            "ticks": ref["ticks"], "success": ref["success"],
            "hard": ref["hard"], "errors": ref["errors"],
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", help="Re-simulate a disclosed walk case, e.g. r000000")
    parser.add_argument("--task", choices=TASKS)
    parser.add_argument("--speed", type=float, choices=[0.12, 0.16, 0.20])
    parser.add_argument("--seed", type=int, help="0 for nominal body, nonzero for randomization")
    parser.add_argument("--family", type=int, choices=range(4))
    parser.add_argument("--model", type=Path, help="Optional authorized velstand ONNX")
    parser.add_argument("--require-pass", action="store_true", help="Exit 1 on Code task failure")
    parser.add_argument("--require-exact", action="store_true", help="Exit 1 on archive mismatch")
    parser.add_argument("--view", action="store_true", help="Loop the new Code run in a MuJoCo viewer")
    args = parser.parse_args()
    if args.view and args.model:
        parser.error("Use --view for Code alone, without --model")
    if args.case:
        if any(x is not None for x in (args.task, args.speed, args.seed, args.family)):
            parser.error("An archived case already specifies task, speed, seed and family")
        try:
            case = archived_case(args.case)
        except ValueError as exc:
            parser.error(str(exc))
    else:
        if args.require_exact:
            parser.error("--require-exact needs --case")
        if (args.seed or 0) < 0 or (args.family and not args.seed):
            parser.error("Use a positive seed for a randomized family")
        task = args.task or "short"
        if args.speed is not None and task not in ("short", "long"):
            parser.error("--speed only applies to short and long")
        omni = task in SINGLE or task in MULTI
        case = dict(id="independent", task="omni" if omni else task,
                    seed=args.seed or 0, family=args.family or 0,
                    command=task if omni else None,
                    vx=(args.speed or 0.2) if task in ("short", "long") else 0)
    rt = Runtime(args.model)
    preview = [] if args.view else None
    rows = evaluate(rt, case, preview)
    if args.case:
        compare(rows, case)
    print(json.dumps(dict(controller=rt.manifest["id"], case=case["id"],
                          task=case["task"], command=case["command"], vx=case["vx"],
                          seed=str(case["seed"]), family=case["family"], results=rows),
                     indent=2, allow_nan=False))
    if args.view:
        from .viewer import play
        play(rt.sim.m, preview[0])
    if args.require_pass and not rows["code"]["success"]:
        return 1
    if args.require_exact and not all(r["reference"]["same_trajectory"] and
                                      r["reference"]["same_verdict"] for r in rows.values()):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
