"""Archive T01 outputs without executing policies. Run from the repository root.

python -B -m terrain.archive dev01 terms01 terms02 harddev refine01
python -B -m terrain.archive --check

JSON metadata is stored as LF text for Git. Gzip contains the original bytes
including Windows line endings. CSV digests refer to the archived files. The
launch commit and per-source digests in design.json are distinct evidence.
"""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import gzip
from hashlib import sha256
import io
import itertools
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
EVIDENCE = ROOT / "evidence"
INDEX = ROOT / "EXPERIMENT_REGISTRY.csv"
PREFIX = "3bbe7c13f0b181b07c5a6b01f05935daeff84842d611e06d001af7e85c5dec60"
SCRIPTS = {
    "terms01": "python -m terrain.explore",
    "terms02": 'python -c "from terrain.explore import batch,triggered,screen;'
               "batch('terms02', triggered(), screen(), 10)\"",
    "refine01": "python -m terrain.refine",
    "sweep01": "python -m terrain.search",
    "teachdev": "python -m terrain.teacher screen",
    "teachcross": "python -m terrain.teacher cross f00 f06 f07",
    "teachtest": "python -m terrain.teacher test --model local/model/policy.onnx",
    "bounded": "python -m terrain.teacher bounded --model local/model/policy.onnx",
}
NOTES = {
    "dev01": "q09 exploration. Ignore vx_err/vy_err/turn_err (pre-unit fix).",
    "terms01": "Aborted on protective refusal. Prefix excluded from all results. "
               "Ignore tracking RMS. Untracked test_contact.py listed in design.",
    "terms02": "Single-factor screen including protective refusals.",
    "harddev": "Wood stress exploration. Untracked gate.py/test_gate.py listed in design.",
    "refine01": "Eight-frame pitch and flexion screen.",
    "sweep01": "Coordinated feedback search on a subset of refine01.",
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def command(m):
    name = m["batch"]
    if name in SCRIPTS:
        return SCRIPTS[name]
    args = m["args"]
    if args and args[0]==name and args[1:2] in (["forward"],["reverse"],["stresses"]):
        return subprocess.list2cmdline(["python","-m","terrain.panel",*args])
    if args and args[0] == name:
        return subprocess.list2cmdline(["python", "-m", "terrain.run",
                                        *("local/model/policy.onnx" if a == "<local>" else a for a in args)])
    # For a programmatic batch, copy the archived design to the launch checkout.
    model = "'local/model/policy.onnx'" if m["reference"] else "None"
    return ('python -c "import json;from terrain.run import batch;'
            f"m=json.load(open('terrain/evidence/{name}/design.json'));"
            f"batch('{name}',map(tuple,m['cases']),m['variants'],m['workers'],{model})\"")


def inspect(folder):
    name = folder.name
    partial = name == "terms01"
    meta = "incomplete.json" if partial else "complete.json"
    require(not (folder / ("complete.json" if partial else "incomplete.json")).exists(),
            f"{name}: conflicting completion state")
    design = (folder / "design.json").read_bytes()
    final = (folder / meta).read_bytes()
    m, end = json.loads(design), json.loads(final)
    require(m["batch"] == name and re.fullmatch("[0-9a-f]{40}", m["version"]), f"{name}: launch metadata")
    cases, actors = m["cases"], m["variants"]
    require(cases and actors and len(set(map(tuple, cases))) == len(cases), f"{name}: invalid cases")
    plan = itertools.product(cases, actors)
    tally, digest = Counter(), sha256()
    z = folder / "stats.jsonl.gz"
    count = 0
    with gzip.open(z, "rb") as stream:
        for count, line in enumerate(stream, 1):
            digest.update(line)
            row = json.loads(line)
            actual = ([row[k] for k in ("seed", "task", "kind", "stress")], row["actor"])
            require(actual == next(plan, None), f"{name}: unexpected case or actor at {count}")
            actor = row["actor"]
            tally.update({actor+"/n": 1, actor+"/pass": int(row["success"]), actor+"/fall": int(row["fall"])})
    require(digest.hexdigest() == end["sha256"], f"{name}: original stats digest mismatch")
    planned = len(cases) * len(actors)
    if partial:
        require(end["sha256"] == PREFIX and end["status"] == "aborted_prefix"
                and 0 < count < planned, f"{name}: unknown prefix")
    else:
        require(count == planned and dict(tally) == end["totals"], f"{name}: invalid completion accounting")
    seeds = {c[0] for c in cases}
    return dict(batch=name, status="aborted_prefix" if partial else "complete",
                utc_start=datetime.fromtimestamp(m["start"], timezone.utc).isoformat(timespec="milliseconds"),
                elapsed_s=end.get("elapsed_s", ""), launch_head=m["version"], command=command(m),
                prerequisite=("refine01" if name in ("sweep01","teachdev") else
                              "dev01 with --save" if name in ("terms01","terms02","refine01") else ""),
                seed_min=min(seeds), seed_max=max(seeds), planned_machines=len(seeds),
                tasks=" ".join(sorted({c[1] for c in cases})), kinds=" ".join(sorted({c[2] for c in cases})),
                stress=" ".join(sorted({c[3] for c in cases})), actors=" ".join(actors),
                planned_pairs=len(cases), planned_rollouts=planned, recorded_rows=count,
                pass_fall_per_actor="" if partial else " ".join(
                    f"{a}={tally[a+'/pass']}/{tally[a+'/fall']}" for a in actors),
                archive=f"evidence/{name}/", metadata=meta, design_sha256=sha256(design).hexdigest(),
                metadata_sha256=sha256(final).hexdigest(), stats_sha256=digest.hexdigest(),
                gzip_sha256=sha256(z.read_bytes()).hexdigest(), note=NOTES.get(name, ""))


def archive(name):
    require(re.fullmatch(r"[A-Za-z0-9_-]+", name), "invalid batch name")
    run = ROOT.parent / "runs" / "terrain" / name
    dest = EVIDENCE / name
    meta = "complete.json"
    if name == "terms01":
        require(not (run / meta).exists(), "terms01 was an aborted screen")
        meta = "incomplete.json"
        end = json.dumps(dict(status="aborted_prefix", sha256=PREFIX, reason=NOTES[name]), indent=2).encode()
    else:
        end = (run / meta).read_bytes()
    raw = (run / "stats.jsonl").read_bytes()
    require(sha256(raw).hexdigest() == json.loads(end)["sha256"], f"{name}: changed or incomplete input")
    files = {"design.json": (run / "design.json").read_bytes().replace(b"\r\n", b"\n"),
             meta: end.replace(b"\r\n", b"\n")}
    if dest.exists():
        require(all((dest / f).read_bytes() == data for f, data in files.items())
                and inspect(dest)["stats_sha256"] == sha256(raw).hexdigest(),
                f"{name}: refusing to overwrite existing archive")
        return
    with tempfile.TemporaryDirectory(dir=EVIDENCE, prefix=".stage-") as tmp:
        staged = Path(tmp) / name
        staged.mkdir()
        for f, data in files.items():
            (staged / f).write_bytes(data)
        (staged / "stats.jsonl.gz").write_bytes(gzip.compress(raw, compresslevel=6, mtime=0))
        inspect(staged)
        staged.rename(dest)


def registry(check=False):
    rows = [inspect(p) for p in EVIDENCE.iterdir() if p.is_dir() and (p / "design.json").is_file()]
    require(rows, "no archived batches")
    rows.sort(key=lambda r: (r["utc_start"], r["batch"]))
    text = io.StringIO(newline="")
    writer = csv.DictWriter(text, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    data = text.getvalue().encode("utf8")
    if not INDEX.exists() or INDEX.read_bytes() != data:
        require(not check, "registry differs from archive")
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            path = Path(tmp) / INDEX.name
            path.write_bytes(data)
            os.replace(path, INDEX)
    for r in rows:
        print(r["batch"], r["status"], r["recorded_rows"], r["stats_sha256"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="verify archives and index without writing")
    parser.add_argument("batches", nargs="*")
    args = parser.parse_args()
    if args.check and args.batches:
        parser.error("--check reads all archives and takes no batch names")
    for batch in args.batches:
        archive(batch)
    registry(args.check)
