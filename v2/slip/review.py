"""Offline table and denominator checks. Only the stdlib and this folder are needed."""

from collections import Counter
import csv
import gzip
import hashlib
import json
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent


def require(ok, note):
    if not ok:
        raise ValueError(note)


def verify():
    for folder in ("results", "shadow", "persistence"):
        d = HERE / folder
        meta = json.loads((d / "manifest.json").read_bytes())
        files = {d / name: expected for name, expected in meta.get("output", meta.get("hashes", {})).items()}
        if "proxy" in meta:
            files[HERE / "proxy.h"] = meta["proxy"]
        if "input" in meta:
            files.update({HERE / name: expected for name, expected in meta["input"].items()})
        for f, sha in files.items():
            require(hashlib.sha256(f.read_bytes()).hexdigest() == sha, f"file digest {f}")


def rows(name):
    path = HERE / name
    with (gzip.open(path, "rt", encoding="utf8") if name.endswith(".gz") else path.open(encoding="utf8")) as f:
        return list(csv.DictReader(f))


def summary():
    verify()
    data = rows("results/events.csv")
    g = {r["case"]: r for r in data if r["actor"] == "g22"}
    controls = rows("results/matched.csv")
    slide = [r for r in g.values() if int(r["new_slide"])]
    require(len(data) == 232 and len(slide) == 33, "replay rows")
    counts = Counter()
    for r in slide:
        first = int(r["first50"])
        start = int(r["load_start"])
        prior = int(r["base_ticks"])
        require(first >= int(r["response"]) >= int(r["raw"]) == int(r["first"]), "event order")
        require(float(r["base_peak_mm"]) <= 50 < float(r["peak_mm"]), "unpaired threshold")
        require((first >= prior) == (float(r["common_peak_mm"]) <= 50), "exposure")
        require(abs(float(r["focus_mm"]) - float(r["pre_response_mm"]) -
                    float(r["after_response_mm"])) < 1e-6, "path sum")
        counts["after_stop"] += int(r["after_stop"])
        counts["after_q09"] += first >= prior
        counts["entire_interval_after_q09"] += start >= prior
        counts["first_load_is_max"] += int(r["max_step_frame"]) == start
        counts["preceding_frame_clear"] += int(r["prev_clear"])
        counts["prior_tilt10"] += bool(r["first10"]) and int(r["first10"]) < first
        counts["rescued"] += int(r["base_fall"]) and not int(r["fall"])
        counts["rescued_extension"] += int(r["base_fall"]) and not int(r["fall"]) and first >= prior
        counts["previously_failed"] += not int(r["base_pass"])
    results = dict(counts)
    for mode in ("full", "partial"):
        links = [r for r in controls if r["mode"] == mode]
        require(len(links) == 33 and all(r["same_task"] == "1" for r in links), "control mismatch")
        gap = [float(g[r["target"]]["first_load_mm"])-float(g[r["control"]]["first_load_mm"]) for r in links]
        results["matched_" + mode] = dict(
            unique=len({r["control"] for r in links}), same_ground=sum(int(r["same_ground"]) for r in links),
            first_increment_larger=sum(v > 0 for v in gap), median_gap_mm=round(median(gap), 3))
    for label, subset in (("all", slide), ("stop", [r for r in slide if r["decision_phase"] == "stop"])):
        results[label] = dict(n=len(subset), machines=len({r["seed"] for r in subset}),
            **{k: round(median(float(r[k]) for r in subset), 3) for k in
               ("first_load_mm", "first_load_N", "delay", "landing_to_cross", "peak_mm", "N_at_cross")})
    links = rows("results/gate13.csv")
    require(sum(len(r["actors"].split()) for r in links) == 28 and len(links) == 8, "duplicate attribution")
    raw = rows("persistence/q09.csv.gz")
    flagged = [r for r in raw if r["first_2"]]
    fallen = [r for r in flagged if int(r["fall"])]
    results["q09"] = dict(n=len(raw), exposed=sum(int(r["exposed"]) for r in raw), alarm=len(flagged),
                         passed=sum(int(r["passed"]) for r in flagged), wood=sum(r["kind"] == "wood" for r in flagged),
                         fall=len(fallen), slide=sum(int(r["slide"]) for r in flagged),
                         before10=sum(int(r["lead10_2"]) > 0 for r in fallen),
                         lead10=median(int(r["lead10_2"]) for r in fallen),
                         lead_end=median(int(r["lead_end_2"]) for r in fallen))
    require(results["q09"]["n"] == 16800, "missing shadow data")
    for r in rows("persistence/counts.csv"):
        if r["signal"] == "joint" and int(r["consecutive"]) == 2:
            results[r["layer"]] = {k: int(r[k]) for k in
                                     ("n", "any_alarm", "before50", "before_landing") if r[k]}
    return results


if __name__ == "__main__":
    print(json.dumps(summary(), indent=2, sort_keys=True))
