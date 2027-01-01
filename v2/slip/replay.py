"""Reproduce only the previously recorded development interventions, one process."""

from contextlib import contextmanager
from collections import Counter

import numpy as np

from sim import native
from terrain import bench
from v2 import trial
from .source import HERE, RUNS, choose, key, load, require, sha

CACHE = HERE / ".cache"


@contextmanager
def local_build():
    """Redirect the existing TinyCC build cache only. Source, flags and physics stay intact."""
    old_build, old_compile = native.build, native.compile_text
    old_bench, old_trial = bench.compile_text, trial.compile_text

    def here(fn):
        def apply(*args, **kwargs):
            before = native.HERE
            try:
                native.HERE = HERE
                return fn(*args, **kwargs)
            finally:
                native.HERE = before
        return apply

    try:
        native.build = here(old_build)
        bench.compile_text = trial.compile_text = here(old_compile)
        yield
    finally:
        native.build = old_build
        bench.compile_text, trial.compile_text = old_bench, old_trial


def cached(row):
    return CACHE / (row["trajectory"] + ".npz")


def read(path, row):
    with np.load(path, allow_pickle=False) as data:
        y, aux = data["y"], data["aux"]
    require(y.shape == (row["ticks"] + int(row["refused"]), 96), "length")
    require(sha(y.tobytes()) == row["trajectory"], "trajectory mismatch")
    # A refusal row has no physical pose and no acceleration of physical time.
    return y[:row["ticks"]], aux[:row["ticks"]]


def run(batch, cfg, rows):
    src = (RUNS / batch / "source.c").read_bytes().decode("utf8")
    extended = batch == "gate13"
    require(sha(src.encode()) == cfg["controller"], "controller changed")
    trial.initialize(src, cfg["variants"], None, extended)
    actual = {}

    def score(y, mode, segments, x, aux, events):
        actual.update(y=y, aux=aux)
        return original(y, mode, segments, x, aux, events)

    original = trial.base_score
    trial.base_score = score
    try:
        for r in rows:
            if cached(r).exists():
                read(cached(r), r)
                continue
            trial.material = r["kind"]
            actor = r["actor"]
            kwargs = {"actor": "code"} if actor == "code" else {
                "actor": "adaptive", "knobs": cfg["variants"][actor]}
            if extended:
                require(not r["refused"], "panel requires actual poses")
                actual.clear()
                out = trial.sim.run(*key(r), **kwargs)
                y, aux = actual["y"], actual["aux"]
            else:
                out, y, aux = trial.sim.run(*key(r), trace=True, **kwargs)
            require(out["trajectory"] == r["trajectory"] == sha(y.tobytes()), f"mismatched replay {key(r)}")
            require(all(out[k] == r[k] for k in
                        ("success", "hard", "errors", "slip_mm", "fall", "first_trigger", "trigger", "ticks")),
                    "different grade")
            with cached(r).open("xb") as f:
                np.savez_compressed(f, y=y, aux=aux[:len(y)])
    finally:
        trial.base_score = original


def main():
    x, screens = load()
    jobs, _, _ = choose(x, screens)
    CACHE.mkdir(exist_ok=True)
    print(Counter((name, mode) for name, _, _, mode in jobs), flush=True)
    n = 0
    with local_build():
        for name, (cfg, _, _) in screens.items():
            rows = [r for batch, _, r, _ in jobs if batch == name]
            if name == "gate13":
                rows.extend({key(a): a for batch, a, _, _ in jobs if batch == name}.values())
            # Distinct commands can share one trajectory up to the same early fall.
            write = list({r["trajectory"]: r for r in rows if not cached(r).exists()}.values())
            n += len(write)
            if write:
                run(name, cfg, write)
            for r in rows:
                read(cached(r), r)
            print(name, "verified", len(rows), "new", len(write), flush=True)
    print("Physical replays:", n)


if __name__ == "__main__":
    main()
