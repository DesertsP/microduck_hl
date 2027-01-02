"""Pure-C Fusion v1 MuJoCo simulation CLI (walk, terrain, push recovery, sit-to-stand)."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

for _env_name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_env_name] = "1"

from .rollouts.supervisor_bench import SUPERVISOR_TASKS, SupervisorBench  # noqa: E402
from .rollouts.terrain import KINDS as SURFACES  # noqa: E402

VARIANTS = ("m03", "m02", "frozen")
DEFAULT_IMPULSES = {
    "push": 0.24,
    "rise": 0.80,
    "denied": 0.80,
    "revoke": 0.80,
    "push_stand": 0.92,
}


def _passed(task: str, metrics: dict[str, object]) -> bool:
    if task == "rise":
        return bool(metrics["pass_case"] or metrics["service"])
    if task in ("denied", "revoke"):
        return bool(metrics["hard"] == -1)
    return bool(metrics["pass_case"])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="List variants, tasks, and surfaces")
    parser.add_argument(
        "--variant",
        choices=VARIANTS,
        default="m03",
        help="Fusion controller variant (default: m03 supervisor + rise damping)",
    )
    parser.add_argument(
        "--task",
        choices=SUPERVISOR_TASKS,
        default="steady",
        help="Closed-loop task scenario (default: steady)",
    )
    parser.add_argument(
        "--surface",
        choices=SURFACES,
        default="wood",
        help="Ground surface contact model (default: wood)",
    )
    parser.add_argument(
        "--hz",
        type=int,
        choices=(10, 20, 25, 50, 100),
        default=50,
        help="Command stream update rate in Hz (default: 50)",
    )
    parser.add_argument("--seed", type=int, default=0, help="0 for nominal, positive for randomized")
    parser.add_argument("--impulse", type=float, help="Push impulse magnitude in N*s")
    parser.add_argument("--direction", type=int, choices=range(8), default=0, help="Push direction")
    parser.add_argument("--require-pass", action="store_true", help="Exit non-zero if task fails")
    parser.add_argument("--view", action="store_true", help="Loop rollout in MuJoCo 3D viewer")
    parser.add_argument("--video", type=Path, help="Save H.264 .mp4 replay (requires --extra video)")
    parser.add_argument(
        "--rate", type=float, choices=(0.25, 0.5, 1.0, 2.0), help="Playback speed only"
    )
    args = parser.parse_args(argv)

    if args.list:
        print("Variants:", *VARIANTS)
        print("Tasks   :", *SUPERVISOR_TASKS)
        print("Surfaces:", *SURFACES)
        return 0

    show = args.view or args.video is not None
    if args.rate and not show:
        parser.error("--rate only affects playback. Use --view or --video")
    if args.video:
        if args.video.suffix.lower() != ".mp4" or args.video.exists():
            parser.error("--video requires a new .mp4 path")
        from importlib.util import find_spec

        if not find_spec("imageio_ffmpeg") or not find_spec("PIL"):
            parser.error("Install video extras with: uv run --locked --extra video python -m sim ...")

    impulse = (
        args.impulse if args.impulse is not None else DEFAULT_IMPULSES.get(args.task, 0.0)
    )
    bench = SupervisorBench(with_onnx_baselines=False)
    preview: list = [] if show else None  # type: ignore[assignment]
    result = bench.run_variant(
        variant=args.variant,
        task=args.task,
        hz=args.hz,
        seed=args.seed,
        surface=args.surface,
        impulse=impulse,
        direction=args.direction,
        preview=preview,
    )
    ok = _passed(args.task, result["metrics"])
    payload = {
        "policy": "fusion_v1",
        "variant": args.variant,
        "task": args.task,
        "surface": args.surface,
        "hz": args.hz,
        "seed": args.seed,
        "impulse": impulse,
        "direction": args.direction,
        "passed": ok,
        "metrics": result["metrics"],
    }
    print(json.dumps(payload, indent=2, allow_nan=False))

    if show and preview is not None:
        from .render.viewer import play

        model = bench.full_sim.sim.m
        label = f"fusion_{args.variant}_{args.task}"
        if args.video:
            from .render.video import render

            render(args.video, model, preview[0], label, result["metrics"], args.rate or 1.0)
        if args.view:
            play(model, preview[0], label, args.rate or 1.0)

    return int(args.require_pass and not ok)


if __name__ == "__main__":
    raise SystemExit(main())
