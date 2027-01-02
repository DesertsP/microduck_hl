"""Preserve five diagnostic development pairs in a deduplicated float64 stream."""
import argparse
import gzip
from pathlib import Path

from .audit import dump, load, records, require, sha

EVIDENCE = Path(__file__).resolve().parent / "evidence"
BATCH = EVIDENCE / "f39_check02"
INDEX = EVIDENCE / "samples.json"
STREAM = EVIDENCE / "samples.f64.gz"
CASES = (43, 326, 539, 1034, 1213)


def selected():
    design = load((BATCH / "design.json").read_bytes())
    require(design["stage"] == "development", "development records only")
    for index, case, group, _ in records(BATCH, design):
        if index in CASES:
            for row in group:
                yield index, case, row


def preserve(folder):
    import numpy as np

    samples = []
    offsets = {}
    stream = bytearray()
    for index, case, row in selected():
        with np.load(folder / f"{index}.npz", allow_pickle=False) as traces:
            y = traces[row["actor"]]
            data = y.astype("<f8", copy=False).tobytes()
        key = sha(data)
        require(key == row["trajectory"] and y.shape[1] == 96, "unverified input")
        if key not in offsets:
            offsets[key] = len(stream)
            stream.extend(data)
        samples.append(dict(index=index, case=case, actor=row["actor"], offset_bytes=offsets[key],
                            rows=len(y), sha256=key))
    payload = gzip.compress(stream, compresslevel=6, mtime=0)
    with STREAM.open("xb") as f:
        f.write(payload)
    with INDEX.open("xb") as f:
        f.write(dump(dict(batch=BATCH.name, dtype="<f8", columns=96, order="C",
                          gzip_sha256=sha(payload), samples=samples)))


def verify_samples():
    index, payload = load(INDEX.read_bytes()), STREAM.read_bytes()
    require(index["gzip_sha256"] == sha(payload) and index["batch"] == BATCH.name, "wrong stream")
    data = gzip.decompress(payload)
    require(len(index["samples"]) == 2 * len(CASES), "missing pairs")
    for item, (i, case, row) in zip(index["samples"], selected(), strict=True):
        start = item["offset_bytes"]
        block = data[start:start + 96 * 8 * item["rows"]]
        require(item["index"] == i and item["case"] == case and item["actor"] == row["actor"],
                "incorrect trace identity")
        require(sha(block) == item["sha256"] == row["trajectory"], "trajectory mismatch")
    return len(index["samples"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preserve", type=Path)
    args = parser.parse_args()
    if args.preserve:
        preserve(args.preserve)
    print(verify_samples(), "full 96-column trajectories verified")
