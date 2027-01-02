"""Pure-C Fusion closed-loop regression checks against ``benchmarks/fusion_supervisor_m02.json.gz``.

Runs 100% pure-C with zero private assets by default (verifies both ``frozen`` and
``manual``/m02 actors + m03 rise-damping smoke). Pass ``--with-baselines`` when local
private ONNX and Q12 assets are staged to also verify all 4 actors.
"""

from __future__ import annotations

import argparse
import gzip
import json
import sys
from typing import Any

from .paths import BENCHMARKS_DIR
from .rollouts.supervisor_bench import ACTORS, PURE_C_ACTORS, SupervisorBench

QUICK_TASKS = ("steady", "stop", "rise", "seat")
VERDICT_KEYS = ("pass_case", "service", "hard", "fault", "handoff", "end_up")


def _select_jobs(rows: list[dict[str, Any]], extended: bool) -> list[dict[str, Any]]:
    seen: set[str] = set()
    chosen: list[dict[str, Any]] = []
    for row in rows:
        task = row["job"][0]
        if not extended and task not in QUICK_TASKS:
            continue
        if task not in seen:
            seen.add(task)
            chosen.append(row)
    return chosen


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--extended",
        action="store_true",
        help="Check all 13 closed-loop task categories (default: 4 quick tasks)",
    )
    ap.add_argument(
        "--exact",
        action="store_true",
        help="Require bit-exact trajectory and control-log SHA-256 parity",
    )
    ap.add_argument(
        "--with-baselines",
        action="store_true",
        help="Also verify private ONNX execution and Q12 baselines (requires local assets)",
    )
    args = ap.parse_args(argv)

    bench = SupervisorBench(with_onnx_baselines=args.with_baselines)
    if not args.with_baselines and "onnxruntime" in sys.modules:
        raise RuntimeError("Unrequested onnxruntime imported during pure-C check")

    with gzip.open(BENCHMARKS_DIR / "fusion_supervisor_m02.json.gz") as stream:
        all_rows = json.load(stream)
    selected = _select_jobs(all_rows, args.extended)

    actors = ACTORS if args.with_baselines else PURE_C_ACTORS
    exact = ok = total = 0
    for expected in selected:
        got = (
            bench.run_job(expected["job"])
            if args.with_baselines
            else bench.run_pure_c_job(expected["job"])
        )
        assert got["inputs"] == expected["inputs"], f"Input stream drift on {expected['job']}"
        for actor in actors:
            g_row = got["rows"][actor]
            e_row = expected["rows"][actor]
            same_traj = (
                g_row["trajectory"] == e_row["trajectory"]
                and g_row["control"] == e_row["control"]
            )
            same_verdict = all(g_row[k] == e_row[k] for k in VERDICT_KEYS)
            print(
                f"{expected['job'][0]:8s} {actor:9s} "
                f"{'pass' if g_row['pass_case'] else 'fail':4s} "
                f"{'exact' if same_traj else 'diff-traj':9s} "
                f"{'verdict OK' if same_verdict else 'VERDICT DIFF'}",
                flush=True,
            )
            exact += int(same_traj)
            ok += int(same_verdict)
            total += 1

    # Also verify m03 rise-damping compiles, runs cleanly, and passes nominal walk + soft-mat push
    m03_walk = bench.run_variant(variant="m03", task="steady", surface="wood", seed=0)
    m03_push = bench.run_variant(
        variant="m03", task="push_stand", surface="mat", seed=2741000, impulse=0.92
    )
    m03_ok = bool(m03_walk["metrics"]["pass_case"]) and m03_push["metrics"]["hard"] == -1
    print(
        f"m03 smoke: walk={'pass' if m03_walk['metrics']['pass_case'] else 'fail'}, "
        f"mat_push_hard={m03_push['metrics']['hard']}",
        flush=True,
    )
    print(f"Matching verdicts {ok}/{total}, exact trajectories {exact}/{total}")
    return int(not m03_ok or ok != total or (args.exact and exact != total))


if __name__ == "__main__":
    raise SystemExit(main())
