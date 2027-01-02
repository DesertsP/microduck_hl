"""Recompute paired recovery diagnostics from the archived 24-second trials.

This read-only command uses the standard library and requires no simulator or ONNX.
"""

import gzip
import hashlib
import json
from pathlib import Path
from statistics import median

TRIALS = Path(__file__).parent / "journey" / "trials"
PERIOD_MS = 20


def read_trials(folder=TRIALS):
    """Keep the policy triplets together and verify their common input stream."""
    data = folder / "pairs.jsonl.gz"
    meta = json.loads((folder / "design.json").read_bytes())
    end = json.loads((folder / "end.json").read_bytes())
    with data.open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != end["sha256"]:
            raise ValueError("Recovery archive checksum mismatch")
    if (
        meta["keys"] != ["base", "test", "execution"]
        or len(meta["jobs"]) * 3 != end["episodes"]
    ):
        raise ValueError("Unexpected recovery design")
    with gzip.open(data, "rt", encoding="utf-8") as f:
        for expected, line in zip(meta["jobs"], f, strict=True):
            job, actors = json.loads(line)
            if (
                expected != job
                or len(actors) != 3
                or len({r["shared"] for r in actors}) != 1
            ):
                raise ValueError(f"Unpaired recovery records for {job}")
            yield job, actors


def timing(pairs, candidate_start="fall"):
    """Omit missing events from the latency estimate, retaining their denominator."""
    delta = []
    for candidate, rl in pairs:
        if not (
            0 <= candidate[candidate_start] <= candidate["stable"]
            and 0 <= rl["fall"] <= rl["stable"]
        ):
            continue
        candidate_time = candidate["stable"] - candidate[candidate_start]
        rl_time = rl["stable"] - rl["fall"]
        delta.append((candidate_time - rl_time) * PERIOD_MS)
    return {
        "eligible": len(pairs),
        "observed": len(delta),
        "rl_faster": sum(d > 0 for d in delta),
        "same_time": delta.count(0),
        "median_candidate_minus_rl_ms": median(delta) if delta else None,
    }


def summarize():
    live = [actors for job, actors in read_trials() if job[-1] == "live"]
    common = [actors for actors in live if all(a["fall"] >= 0 for a in actors)]
    pairs = [(c, r) for _, c, r in common]
    deep = [(c, r) for b, c, r in common if all(a["deep_before"] for a in (b, c, r))]
    early = [c for _, c, _ in live if c["relapse"] >= 0 and c["ready"] < 0]
    return {
        "live": len(live),
        "common": timing(pairs),
        "deep": timing(deep),
        "candidate_attempt_vs_rl_fall": timing(pairs, "attempt"),
        "candidate_higher_head_impulse": sum(
            c["head_ns"] > r["head_ns"] for c, r in pairs
        ),
        "median_head_ns_after_first_100ms": {
            key: round(median(a["head_ns"] - a["head100"] for a in group), 3)
            for key, group in zip(("test", "execution"), zip(*pairs), strict=True)
        },
        "relapse_without_service_confirmation": len(early),
        "relapse_before_block": sum(c["relapse"] < c["blocked"] for c in early),
        "median_ms_to_early_relapse": median(
            (c["relapse"] - c["stable"]) * PERIOD_MS for c in early
        ),
    }


if __name__ == "__main__":
    print(json.dumps(summarize(), indent=2))
