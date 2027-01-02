"""The same four disclosed development conditions for the two memory gates and Q33R."""
import argparse
from pathlib import Path
from v2.check import require, digest
from .repaired import versions
from . import filter_test as test

test.ACTORS=("P33","Q33R","P37")
test.HERE=Path(__file__).resolve().parent/"followup"
test.versions=versions


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--run",action="store_true")
    p.add_argument("--workers",type=int,default=7)
    a=p.parse_args()
    stamp=test.HERE/"runner.sha256"
    version=digest(Path(__file__).read_bytes())+"\n"
    if a.run:
        test.HERE.mkdir(exist_ok=False)
        with stamp.open("xb") as f:
            f.write(version.encode())
        test.execute(a.workers)
    require(stamp.read_bytes()==version.encode(),"changed runner")
    test.report(test.review(),a.run)


if __name__=="__main__":
    main()
