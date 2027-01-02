"""Read-only, standard-library audit of the disclosed experiment, from repo root.
No simulator, model, private key file or network needed. Use Python 3.12.
"""
import argparse
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path

ROOT = Path("experiment01")


def read(file):
    return json.loads(file.read_bytes())


def sha(data):
    return hashlib.sha256(data).hexdigest()


def check(test, where):
    if not test:
        raise ValueError(where)


def inputs():
    lock = read(ROOT / "FROZEN.json")
    public = read(ROOT / "DISCLOSED.json")
    check(sha((ROOT / "FROZEN.json").read_bytes()) == public["lock"], "lock")
    eol = read(ROOT / "evidence/frozen_eol.json")
    normalized = []
    for name, expected in lock["inputs"].items():
        # The original lock is immutable. Only the directory and Python
        # package name changed. Verify the exact old bytes, including EOLs.
        prefix = "night01/"
        path = ROOT / name.removeprefix(prefix) if name.startswith(prefix) else Path(name)
        data = path.read_bytes()
        if name.startswith(prefix) and name.endswith(".py"):
            historic = data.replace(b"experiment01", b"night01")
            migrated = historic.replace(b"night01", b"experiment01")
            if name == "night01/seal.py":
                # Git tags and historical tree paths never move.
                migrated = migrated.replace(b'"experiment01/frozen"', b'"night01/frozen"')
                migrated = migrated.replace(b'":experiment01/FROZEN.json"', b'":night01/FROZEN.json"')
            check(migrated == data, name)
            data = historic
        if sha(data) != expected:
            # Reconstruct the original mixed CRLF/LF bytes in memory. Never
            # accept on the strength of the sidecar or a normalized hash alone.
            check(name in eol, name)
            lf = data.replace(b"\r\n", b"\n")
            if name in lock["lf_inputs"]:
                check(sha(lf) == lock["lf_inputs"][name], name)
            parts = lf.split(b"\n")
            for i in eol[name]:
                parts[i] += b"\r"
            check(sha(b"\n".join(parts)) == expected, name)
            normalized.append(name)
    package = ROOT / "release" / lock["id"]
    manifest = read(package / "manifest.json")
    for name, expected in manifest["sha256"].items():
        check(sha((package / name).read_bytes()) == expected, name)
    check((package / "constants.bin").stat().st_size == manifest["doubles"] * 8, "table")
    print("inputs", len(lock["inputs"]), "LF-only differences", len(normalized))
    key = bytes.fromhex(public["key_hex"])
    check(len(key) == 32 and sha(key) == lock["commitment"], "disclosure")
    return lock, public, package, key


def schedule(lock, public, package, key):
    folder = Path("runs/official01")
    data = (folder / "design.json").read_bytes()
    check(sha(data) == public["schedule"], "schedule")
    plan = json.loads(data)
    check(plan["commitment"] == lock["commitment"] and plan["sizes"] == lock["sizes"], "plan")
    check(plan["package"] == sha((package / "manifest.json").read_bytes()), "package")
    counts, indices, seeds = Counter(), Counter(), set()
    rows = 0
    for j, case in enumerate(plan["cases"]):
        group, family = case["group"], case["family"]
        check(case["id"] == f"r{j:06d}" and family in range(4), j)
        while True:
            i = indices[group, family]
            indices[group, family] += 1
            h = hashlib.sha256(key + f"{group}/{family}/{i}".encode()).digest()
            seed = int.from_bytes(h[:8], "little")
            if case["task"] not in ("skill", "recovery") or seed % 4 == family:
                break
        check(seed == case["seed"] and i == case["index"] and seed not in seeds, j)
        seeds.add(seed)
        counts[group, family] += 1
        rows += len(case["policies"])
    check(counts == {(k, f): n // 4 for k, n in lock["tasks"].items() for f in range(4)}, "groups")
    check(len(seeds) == lock["n"], "unique")
    print("scenarios", len(seeds), "planned rows", rows)
    return folder, plan["cases"]


def results(folder, cases):
    archive = read(ROOT / "evidence/traces_official01.json")
    h = hashlib.sha256()
    n = 0
    with (folder / "stats.jsonl").open("rb") as f:
        for c in cases:
            for policy in c["policies"]:
                buf = f.readline()
                h.update(buf)
                row = json.loads(buf)
                check(row["policy"] == policy and row["schedule"] == c["id"]
                      and all(row[k] == c[k] for k in ("seed", "group", "family")), n)
                n += 1
        check(not f.read(), "extra records")
    check(h.hexdigest() == archive["stats"] and n == archive["counts"]["rows"], "statistics")
    print("verified paired rows", n)


def archives():
    items = 0
    for manifest in sorted((ROOT / "checkpoints").glob("*/manifest.json")):
        for name, expected in read(manifest)["files"].items():
            p = manifest.parent / "data" / (name + ".gz")
            with gzip.open(p, "rb") as f:
                check(hashlib.file_digest(f, "sha256").hexdigest() == expected, p)
            items += 1
    print("verified gzip members", items)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--archives", action="store_true")
    parser.add_argument("--schedule", action="store_true")
    parser.add_argument("--results", action="store_true")
    args = parser.parse_args()
    info = inputs()
    if args.schedule or args.results:
        pair = schedule(*info)
    if args.results:
        results(*pair)
    if args.archives:
        archives()
