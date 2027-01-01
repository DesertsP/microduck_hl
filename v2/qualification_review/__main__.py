"""Audit completed V2 qualification evidence without simulations.

Example: python -B -m v2.qualification_review --archive pre29 --archive pre31 --out NEW_FOLDER
Exit 0: protections satisfied and, if supplied, frozen primary goal attained.
Exit 1: protection veto. Exit 2: invalid or inconsistent evidence.
Exit 3: frozen protection satisfied but primary goal unmet or undefined.
"""
import argparse
import json
from pathlib import Path
import sys
import zlib

from terrain.gate import require
from .inputs import archive, bundle, digest, read_freeze
from .report import decision, evaluator_variations, render
from .review import History, compute, link_freeze


def status(records):
    if records[-1]["stage"] == "frozen":
        target = records[-1]
        if not target["protected"]:
            return 1
        return 0 if target["mat"]["goals"]["30"] is True else 3
    return 0 if all(s["protected"] for s in records) else 1


def review(development, final=None, reg_count=None, protocol=None):
    require(development, "supply at least one complete development bundle")
    require(bool(final) == (reg_count is not None), "specify --frozen and --regress-count together")
    require(final or protocol is None, "--protocol requires --frozen")
    tracks = History()
    records = [compute(bundle(paths), tracks) for paths in development]
    provenance = None
    if final:
        path, *panels = final
        f, sha = read_freeze(path)
        match = link_freeze(records, f)
        if protocol is not None:
            require(digest(protocol.read_bytes()) == f["protocol"], "different archived protocol")
        provenance = dict(freeze_sha256=sha, protocol=f["protocol"], protocol_checked=protocol is not None,
                          nominated=match, actor=f["actor"], source=f["source"], knobs=f["knobs"])
        candidate = bundle(panels, f, sha, reg_count)
        records.append(compute(candidate, tracks))
    for r in records:
        r["repeated_q09"] = sum(p["q09_repeated_cases"] for p in r["panels"].values())
    return dict(schema=1, freeze=provenance, sets=records, evaluator_variations=evaluator_variations(records),
                exit_code=status(records))


def write(out, data, check=False):
    files = {"review.json": (json.dumps(data, ensure_ascii=False, sort_keys=True, allow_nan=False,
                                         indent=2)+"\n").encode("utf8"), "REPORT.md": render(data)}
    if check:
        for name, raw in files.items():
            require((out/name).read_bytes() == raw, f"output mismatch {name}")
    else:
        out.mkdir(parents=True, exist_ok=False)
        for name, raw in files.items():
            with (out/name).open("xb") as f:
                f.write(raw)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", action="append", default=[], metavar="DEV_PREFIX",
                   help="development prefix in both archived evidence trees, repeatable")
    p.add_argument("--dev", type=Path, action="append", nargs=4, default=[],
                   metavar=("MAIN", "STRESSES", "FORWARD", "REGRESS"), help="explicit development set")
    p.add_argument("--frozen", type=Path, nargs=5, action="append", default=[],
                   metavar=("FREEZE_JSON", "MAIN", "STRESSES", "FORWARD", "REGRESS"))
    p.add_argument("--regress-count", type=int, help="expected count for frozen regression, fixed before testing")
    p.add_argument("--protocol", type=Path, help="optional archived protocol matching freeze.json")
    p.add_argument("--out", type=Path, required=True, help="fresh directory or existing result for --check")
    p.add_argument("--check", action="store_true", help="read-only byte comparison of both reports")
    a = p.parse_args()
    require(len(a.frozen) <= 1, "only one independent frozen suite")
    require(a.out.is_dir() if a.check else not a.out.exists(),
            "existing report required for --check, fresh folder otherwise")
    data = review([archive(name) for name in a.archive]+a.dev, a.frozen[0] if a.frozen else None,
                  a.regress_count, a.protocol)
    write(a.out, data, a.check)
    for r in data["sets"]:
        print(r["files"]["main"]["batch"], r["actor"], decision(r),
              r["mat"]["base_fall"], "->", r["mat"]["fall"], r["mat"]["goals"])
    return data["exit_code"]


if __name__ == "__main__":
    try:
        code = main()
    except (OSError, EOFError, zlib.error, ValueError, KeyError, TypeError, OverflowError,
            IndexError, AttributeError) as exc:
        print("Evidence error:", exc, file=sys.stderr)
        raise SystemExit(2)
    raise SystemExit(code)
