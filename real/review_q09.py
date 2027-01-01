"""Validate q09 mock-bus evidence offline and emit the public CSV on stdout."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
import zipfile

HERE = Path(__file__).resolve().parent
SLOTS = ("walk", "sit_toggle", "crouch", "idle_chest", "ground_pick", "kick_left",
         "kick_right", "hop_stable", "roulade")
TESTS = ("normal", "handling", "inclined", "drop1", "drop5", "stale", "continuous",
         *SLOTS[1:], "overlap", "drop_action", "cancel", "padlost", "chain09")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def original(path):
    pins = json.loads((HERE / "source.json").read_bytes())
    require(pins["version"] == "q09", "Require the q09 manifest")
    hashes = pins["original_artifacts"]
    with path.open("rb") as src:
        require(hashlib.file_digest(src, "sha256").hexdigest() == hashes["mdzero69-q09.zip"],
                "Unexpected private package")
        src.seek(0)
        with zipfile.ZipFile(src) as archive:
            item, = [n for n in archive.namelist() if n.split("/")[-1] == "host-results.json"]
            payload = archive.read(item)
    require(hashlib.sha256(payload).hexdigest() == hashes["host-results.json"], "Host data mismatch")
    return json.loads(payload)


def replay(path):
    batch = {}
    for line in path.read_bytes().splitlines():
        record = json.loads(line)
        key = record["mode"]
        require(key not in batch, f"Duplicate case: {key}")
        batch[key] = record
    return batch


def summarize(label, batch):
    require(set(batch) == set(TESTS), f"Expected exactly {len(TESTS)} q09 cases")
    checks = batch["normal"]["checks"]
    require(checks["offline"] and checks["steps"] == 2975 and checks["transitions"] == 16
            and checks["ort_loaded"] is False, "Unexpected normal preflight")
    require(batch["padlost"]["actions"]["revoked"] > 0, "Missing pad-loss revocation")
    require(batch["overlap"]["actions"]["denied"] > 0, "Missing overlap denial")
    require(batch["drop_action"]["gaps"] >= 1, "Missing action feedback fault")
    for key in TESTS:
        entry = batch[key]
        act = entry["actions"]
        frames = act["frames"]
        require(entry["mode"] == key and entry["confirmed_off"] is True
                and entry["ort_loaded"] is False, f"{key}: exit checks")
        require(tuple(act["names"]) == SLOTS and len(frames) == len(act["limited"]) == len(SLOTS)
                and frames[0] == entry["walk_frames"] and act["current"] == 0, f"{key}: slot state")
        require(all(type(n) is int and n >= 0 for n in frames + act["limited"]),
                f"{key}: invalid counter")
        if key == "chain09":
            require(frames[0] > 0 and frames[1] >= 350
                    and frames[2:] == [325, 350, 290, 175, 175, 210, 200],
                    "Unexpected action sequence")
            require(not any(act["limited"]) and not any(act[k] for k in ("failed", "revoked", "denied")),
                    "Unexpected action event in chain09")
        yield [label, key, *frames, sum(act["limited"]), act["denied"], act["revoked"], act["failed"],
               entry["gaps"], entry["skipped"], entry["confirmed_off"], entry["ort_loaded"]]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--package", type=Path, help="Original private q09 zip, read as data only")
    cli.add_argument("--rerun", type=Path, help="JSONL from all 20 fixture cases")
    args = cli.parse_args()
    if not (args.package or args.rerun):
        cli.error("Provide --package, --rerun or both")
    rows = []
    if args.package:
        rows.extend(summarize("package", original(args.package)))
    if args.rerun:
        rows.extend(summarize("rerun", replay(args.rerun)))
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(["source", "case", *SLOTS, "limited", "denied", "revoked", "failed",
                  "gaps", "skipped", "confirmed_off", "ort_loaded"])
    out.writerows(rows)


if __name__ == "__main__":
    main()
