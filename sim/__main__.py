"""Simulate the frozen Microduck controller on local MuJoCo physics."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path

for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import numpy as np  # noqa: E402

from research.experiment01 import revision, score  # noqa: E402

from .actions import MODES, RISES, SKILLS, WORLDS, Actions  # noqa: E402
from .frozen_env import MULTI, SINGLE, assess_motion, generate, inputs  # noqa: E402
from .native import TRIAL, Runtime  # noqa: E402

TASKS = ("short", "long", "stand", "cycle", *SINGLE, *MULTI, *SKILLS, *RISES)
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
    if not case or case["task"] not in ("short", "long", "stand", "cycle", "omni", "skill", "recovery"):
        raise ValueError(f"Expected a disclosed case ID, got {key}")
    return case


def evaluate(rt, case, preview=None):
    seed, fam, task = case["seed"], case["family"], case["task"]
    if task in ("skill", "recovery"):
        if set(rt.policies) != {"code"}:
            raise ValueError("The optional velstand baseline applies only to walk")
        if rt.actions is None:
            rt.actions = Actions(rt)
        return rt.actions.simulate(case, preview)
    if task == "omni":
        x, segments = generate(seed, case["command"])
    else:
        x, segments = inputs(seed, task, case["vx"], noise=True)
    result = {}
    for label, actor in rt.policies.items():
        profile = "execution" if label == "execution" else "export"
        c = rt.sim.reset(seed, fam, profile)
        def rollout(policy_fn=actor):
            return rt.sim.run(policy_fn, x, rt.params, stopx=10 if task == "long" else 0)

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
    needles = tuple(k.encode() for k in keys) if len(keys) <= 32 else ()
    with gzip.open(ARCHIVE / "data" / (name + ".gz"), "rb") as f:
        for line in f:
            h.update(line)
            if needles and not any(key in line for key in needles):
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


def passed(row):
    # A static upright body alone does not confirm a completed recovery.
    return row.get("confirmed", row["success"])


def reference(row, ref):
    fields = ["success", "ticks"]
    if row["task"] == "recovery":
        fields += ["confirmed", "phase", "reason", "started", "mask", "detect", "held", "phase_ticks"]
    else:
        fields += ["hard", "errors"]
        if row["task"] == "skill":
            fields += ["eligible"] if row["skill"] == "from_seated" else ["finished"]
    return dict(same_trajectory=row["trajectory"] == ref["trajectory"],
                same_verdict=all(row.get(k) == ref.get(k) for k in fields),
                **{k: ref[k] for k in fields if k in ref})


def compare(rows, case):
    expected = references([case["id"]], rows)
    for name, row in rows.items():
        ref = expected[case["id"], name]
        row["reference"] = reference(row, ref)


def task_name(case):
    if case["task"] == "recovery":
        return "rise_" + case["command"]
    return case["command"] or case["task"]


def scenario(parser, args):
    if args.case:
        if any(x is not None for x in (args.task, args.speed, args.seed, args.family, args.mode, args.world)):
            parser.error("An archive ID fixes all simulation inputs")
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
        if args.mode and task not in RISES:
            parser.error("--mode applies only to rise_*")
        if task in SKILLS or task in RISES:
            seed = args.seed or 0
            if args.family is not None and args.family != seed % 4:
                parser.error("Action and recovery trials use family = seed % 4")
            if args.world and args.world not in WORLDS:
                parser.error("Use --list to see available action worlds")
            return dict(id="independent", task="recovery" if task in RISES else "skill",
                        seed=seed, family=seed % 4, command=RISES.get(task, task),
                        mode=(args.mode or "floor") if task in RISES else None,
                        world=args.world or "nominal", vx=0.)
        if args.world:
            parser.error("--world only applies to skills and recovery")
        omni = task in SINGLE or task in MULTI
        case = dict(id="independent", task="omni" if omni else task,
                    seed=args.seed or 0, family=args.family or 0,
                    command=task if omni else None,
                    vx=(args.speed or 0.2) if task in ("short", "long") else 0)
    return case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="List all tasks and scenario controls")
    parser.add_argument("--case", help="Re-simulate a disclosed case, e.g. r027136")
    parser.add_argument("--task", choices=TASKS)
    parser.add_argument("--speed", type=float, choices=[0.12, 0.16, 0.20])
    parser.add_argument("--seed", type=int, help="0 for nominal body, nonzero for randomization")
    parser.add_argument("--family", type=int, choices=range(4))
    parser.add_argument("--world", help="Optional motor intervention for actions, see --list")
    parser.add_argument("--mode", choices=MODES, help="Recovery setup, default floor")
    parser.add_argument("--model", type=Path, help="Optional authorized velstand ONNX for walking")
    parser.add_argument("--require-pass", action="store_true", help="Require success or confirmed recovery")
    parser.add_argument("--require-exact", action="store_true", help="Exit 1 on archive mismatch")
    parser.add_argument("--view", action="store_true", help="Loop this run in a MuJoCo viewer")
    parser.add_argument("--video", type=Path, help="Save a new .mp4 file (requires --extra video)")
    parser.add_argument("--rate", type=float, choices=(0.25, 0.5, 1., 2.), help="Playback speed only")
    args = parser.parse_args()
    if args.list:
        print("Walk:", *TASKS[:TASKS.index(SKILLS[0])])
        print("Skills:", *SKILLS)
        print("Recovery:", *RISES)
        print("Recovery modes:", *MODES)
        print("Skill and recovery worlds:", *WORLDS)
        return 0
    case = scenario(parser, args)
    action = case["task"] in ("skill", "recovery")
    show = args.view or args.video is not None
    if args.model and (show or action):
        parser.error("Use --model only for walking without --view or --video")
    if args.rate and not show:
        parser.error("--rate only affects playback. Use --view or --video")
    if args.video:
        if args.video.suffix.lower() != ".mp4" or args.video.exists():
            parser.error("--video requires a new .mp4 path")
        from importlib.util import find_spec
        if not find_spec("imageio_ffmpeg") or not find_spec("PIL"):
            parser.error("Install the renderer with uv run --project sim --locked --extra video python -m sim ...")
    rt = Runtime(args.model)
    preview = [] if show else None
    rows = evaluate(rt, case, preview)
    if args.case:
        compare(rows, case)
    print(json.dumps(dict(controller=rt.manifest["id"], case=case["id"],
                          task=case["task"], command=case["command"], vx=case["vx"],
                          world=case.get("world"), mode=case.get("mode"), passed=passed(rows["code"]),
                          seed=str(case["seed"]), family=case["family"], results=rows),
                     indent=2, allow_nan=False))
    if show:
        from .viewer import play
        model = rt.actions.model if action else rt.sim.m
        name = task_name(case)
        if args.video:
            from .movie import render
            render(args.video, model, preview[0], name, rows["code"], args.rate or 1.)
        if args.view:
            play(model, preview[0], name, args.rate or 1.)
    if args.require_pass and not passed(rows["code"]):
        return 1
    if args.require_exact and not all(r["reference"]["same_trajectory"] and
                                      r["reference"]["same_verdict"] for r in rows.values()):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
