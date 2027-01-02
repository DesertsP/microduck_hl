"""Re-evaluate historical controllers on a separate development grid only.
Usage: python -B -m v2.rescue.revisit F01 gate15 r07 --workers 5
Use a different batch prefix if repeating. No formal evaluation results are read.
"""
import argparse
import gzip
import json
from pathlib import Path
import re
from v2 import trial
from v2.check import require

V2 = Path(__file__).resolve().parents[1]


def origin(batch, actor):
    require(re.fullmatch(r"[a-zA-Z0-9_-]+", batch), "batch")
    if re.fullmatch(r"a\d+", batch):
        proof = json.loads((V2/"a"/"evidence"/(batch+".json")).read_bytes())
        raw = gzip.decompress((trial.OUT/"a"/batch/"controller.c.gz").read_bytes())
        expected = proof["audit"][6]
    else:
        require(not batch.startswith("final"), "development only")
        path = V2/"evidence"/batch
        proof = json.loads((path/"design.json").read_bytes())
        require(proof["stage"] != "frozen", "development only")
        raw = (path/"source.c").read_bytes()
        expected = proof["controller"]
    require(trial.sha(raw) == expected and raw.startswith(trial.BASE.encode()), "source identity")
    return raw.decode(), proof["variants"][actor]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("name")
    p.add_argument("batch")
    p.add_argument("actor")
    p.add_argument("--workers", type=int, default=5)
    p.add_argument("--suite", choices=["main", "stresses", "forward", "second"], default="main")
    a = p.parse_args()
    cfg = vars(a)
    src, gains = origin(a.batch, a.actor)
    suite = "main" if a.suite == "second" else a.suite
    # 9659000..9659127 and 9659200..9659455. Stresses and forward are
    # disjoint from those sets (see terrain.panel.suite offsets).
    start = {"main":9659000, "second":9659200, "stresses":9657100, "forward":9656000}[a.suite]
    cases = list(trial.cases(suite, start, 256 if a.suite == "second" else 128))
    require(all(9650000 <= k[0] < 9660000 for k in cases), "development only")
    trial.begin(a.name, cases, {"code":None, a.actor:gains}, src, workers=a.workers,
                extended=suite!="main", args=["v2.rescue.revisit", cfg])


if __name__ == "__main__":
    main()
