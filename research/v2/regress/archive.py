"""Copy a complete, verified batch once into v2/regress/evidence."""
import argparse
from pathlib import Path
import re

from .audit import require, verify


def archive(name):
    require(re.fullmatch(r"[a-zA-Z0-9_-]+", name), "invalid name")
    repo = Path(__file__).resolve().parents[2]
    source = repo / "runs/v2/regress" / name
    target = repo / "v2/regress/evidence" / name
    expected = verify(source)
    target.mkdir(parents=True, exist_ok=False)
    for filename in ("design.json", "source.c", "knobs.json", "stats.jsonl.gz", "summary.json", "complete.json"):
        with (target / filename).open("xb") as f:
            f.write((source / filename).read_bytes())
    require(verify(target) == expected, "archive mismatch")
    print(target, expected["totals"], "gate", expected["pass_regression"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", nargs="+")
    for name in parser.parse_args().batch:
        archive(name)
