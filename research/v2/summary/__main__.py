"""Rebuild the V2 evidence summary. This command only reads completed trials."""

import argparse
import csv
import gzip
from io import BytesIO, StringIO
import json
from pathlib import Path
import sys
import zlib

from v2.check import digest, require
from .aggregate import DRAWS, SEED, Tables
from .evidence import HERE, ROOT, SUITES, read_all
from .report import report


def encode_table(rows, compressed):
    buf = StringIO(newline="")
    writer = csv.DictWriter(buf, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    for row in rows:
        writer.writerow({k: int(v) if type(v) is bool else v for k, v in row.items()})
    raw = buf.getvalue().encode("utf8")
    if not compressed:
        return raw
    stream = BytesIO()
    with gzip.GzipFile(filename="", mode="wb", fileobj=stream, compresslevel=5, mtime=0) as f:
        f.write(raw)
    return stream.getvalue()


def build(suites, meta):
    tables = Tables()
    for suite, cases in suites.items():
        tables.add(suite, cases, meta["actor"])
    files = {"REPORT.md": report(tables, meta).encode("utf8")}
    for name in ("groups.csv", "reasons.csv", "intervals.csv", "tails.csv.gz", "cases.csv.gz", "special.csv"):
        rows = getattr(tables, name.split(".")[0])
        if rows:
            files[name] = encode_table(rows, name.endswith(".gz"))
    scripts = [HERE / name for name in ("__init__.py", "__main__.py", "evidence.py", "aggregate.py", "report.py")]
    scripts += [ROOT / name for name in ("v2/PROTOCOL.md", "v2/check.py", "terrain/gate.py")]
    manifest = dict(meta, gates=tables.gates, bootstrap={"draws": DRAWS, "seed": SEED, "unit": "paired machine"},
                    review={p.relative_to(ROOT).as_posix(): digest(p.read_bytes()) for p in scripts},
                    output={name: digest(data) for name, data in files.items()})
    files["manifest.json"] = (json.dumps(manifest, ensure_ascii=False, sort_keys=True, allow_nan=False,
                                         indent=2) + "\n").encode("utf8")
    return files, manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for suite in SUITES:
        parser.add_argument("--" + suite, type=Path, required=suite == "main", help="complete v2.trial folder")
    parser.add_argument("--actor", required=True)
    parser.add_argument("--freeze", type=Path, help="explicit freeze.json for all three frozen batches only")
    parser.add_argument("--out", type=Path, required=True, help="fresh folder or previous result with --check")
    parser.add_argument("--check", action="store_true", help="compare prior results byte for byte without writing")
    args = parser.parse_args()
    if args.check:
        require(args.out.is_dir(), "missing report directory")
    else:
        require(not args.out.exists(), "choose a fresh directory, or use --check")
    paths = {s: getattr(args, s) for s in SUITES if getattr(args, s)}
    suites, meta = read_all(paths, args.actor, args.freeze)
    files, manifest = build(suites, meta)
    if not args.check:
        args.out.mkdir(parents=True, exist_ok=False)
    for name, data in files.items():
        target = args.out / name
        if args.check:
            require(target.read_bytes() == data, f"mismatch {name}")
        else:
            with target.open("xb") as f:
                f.write(data)
    print(manifest["stage"], args.actor, "verified" if args.check else "written", len(files), "files")
    for suite, gates in manifest["gates"].items():
        c = gates["counts"]
        print(suite, "PROTECTED" if gates["protected_gates"] else "VETO", "n", c["n"],
              "new falls", c["new_fall"], "new hard", c["new_hard"], "wood changed", c["protected"])


if __name__ == "__main__":
    try:
        main()
    except (OSError, EOFError, zlib.error, ValueError, KeyError, TypeError, OverflowError) as exc:
        print("Incomplete or inconsistent evidence:", exc, file=sys.stderr)
        raise SystemExit(2)
