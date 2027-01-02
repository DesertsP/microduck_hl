"""Reject incomplete pairs and summarize each setting separately."""

import argparse
import csv
import json
from itertools import product
from pathlib import Path
from statistics import median


def read(directory):
    config = json.loads((directory / "config.json").read_bytes())
    expected = set(
        product(
            [c["seed"] for c in config["cases"]],
            config["profiles"],
            config["speeds"],
            config["policies"],
        )
    )
    samples = {}
    with (directory / "episodes.csv").open(encoding="utf8", newline="") as f:
        for row in csv.DictReader(f):
            key = int(row["seed"]), row["profile"], float(row["vx"]), row["policy"]
            if key not in expected:
                raise ValueError(f"duplicate or unexpected {key}")
            expected.remove(key)
            samples[key] = row
    if expected:
        raise ValueError(f"{len(expected)} missing rows")
    return config, samples


def summarize(directory):
    c, rows = read(directory)
    for profile, vx, policy in product(c["profiles"], c["speeds"], c["policies"]):
        all_rows = [rows[case["seed"], profile, vx, policy] for case in c["cases"]]
        completed = [r for r in all_rows if r["status"] == "complete"]

        def med(name, absolute=False, subset=completed):
            vals = [float(r[name]) for r in subset if r[name]]
            return (
                round(median(list(map(abs, vals)) if absolute else vals), 2)
                if vals
                else None
            )

        def started(r):
            return bool(r["onset_s"]) and int(r["alternations"]) >= 2

        yield {
            "profile": profile,
            "vx": vx,
            "policy": policy,
            "n": len(all_rows),
            "failed": len(all_rows) - len(completed),
            "over": sum(int(r["over_ticks"]) > 0 for r in all_rows),
            "started": sum(map(started, completed)) if vx else None,
            "median_dx_mm": med("dx_mm"),
            "median_abs_dy_mm": med("dy_mm", True),
            "median_abs_yaw_deg": med("yaw_deg", True),
            "median_stop_mm": med("stop_excursion_mm"),
            "median_peak_tilt_deg": med("peak_tilt_deg"),
            "median_drift_mm": med("drift_mm"),
        }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory", type=Path)
    for row in summarize(cli.parse_args().directory):
        print(json.dumps(row, allow_nan=False))
