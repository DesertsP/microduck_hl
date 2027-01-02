"""Audit stop timing and reversal flags without altering the physical grade."""

from collections import defaultdict
import csv
import gzip
import hashlib
from io import StringIO
import json
from pathlib import Path

import numpy as np
from terrain.gate import require, validate

HERE = Path(__file__).resolve().parent
COLUMNS = ("t", "tilt", "pitch_end", "pitch_start", "pitch_sensed", "pitch_unfiltered",
           "gyro_y", "left_n", "right_n", "x", "y", "target_step_rad", "read", "V", "clamped")
FIELDS = ("seed", "kind", "task", "imu", "lag", "supply", "median3", "hold")


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def encoded(raw):
    return (json.dumps(raw, sort_keys=True, indent=2, allow_nan=False) + "\n").encode()


def table(rows):
    buf = StringIO(newline="")
    writer = csv.DictWriter(buf, list(rows[0]), lineterminator="\n")
    writer.writeheader()
    for row in rows:
        writer.writerow({k: int(v) if isinstance(v, (bool, np.bool_)) else
                         format(v, ".10g") if isinstance(v, (float, np.floating)) else v for k, v in row.items()})
    return buf.getvalue().encode("utf8")


def read():
    path = HERE / "evidence"
    end = json.loads((path/"complete.json").read_bytes())
    for k, v in end["files"].items():
        require(sha((path/k).read_bytes()) == v, "digest mismatch " + k)
    parity = json.loads((path/"parity.json").read_bytes())
    require(len(parity) == 24 and all(r["original"] == r["diagnostic"] for r in parity), "parity")
    d = json.loads((path/"design.json").read_bytes())
    require(d["stage"] == "development" and d["workers"] == 1 and
            tuple(d["fields"]) == FIELDS and tuple(d["columns"]) == COLUMNS, "design")
    raw = gzip.decompress((path/"stats.jsonl.gz").read_bytes())
    stream = gzip.decompress((path/"post.bin.gz").read_bytes())
    require(sha(raw) == end["records_sha256"] and sha(stream) == end["post_sha256"], "raw hash")
    frames = np.frombuffer(stream, dtype="<f8").reshape(-1, len(COLUMNS))
    require(np.isfinite(frames).all(), "invalid telemetry")
    require(len(d["jobs"]) == end["cases"] == 1152, "count")
    out = {}
    offset = 0
    machines, surfaces = {}, {}
    for line, job in zip(raw.splitlines(), d["jobs"], strict=True):
        r = json.loads(line)
        k = tuple(job)
        require(k == tuple(r[f] for f in FIELDS) and k not in out and 9656000 <= k[0] < 9656016, "case")
        validate(r, k)
        require(machines.setdefault(r["seed"], r["config_sha256"]) == r["config_sha256"] and
                surfaces.setdefault(k[:2], r["surface"]) == r["surface"], "unpaired")
        require(r["voltage"] == (7.15 if r["supply"] in ("low", "both") else r["native_V"]) and
                r["drop"] == (.30 if r["supply"] in ("sag", "both") else r["native_drop"]), "power")
        require(r["vel_lag_ms"] == 20 and r["voltage_min"] >= 7 and
                (not r["median3"] or r["imu"] == 0), "lag or clamp")
        m = max(0, r["ticks"] - 249)
        trace = frames[offset:offset+m]
        offset += m
        block = dict(zip(COLUMNS, trace.T))
        require(np.array_equal(block["t"], np.arange(249, r["ticks"])), "bad timeline")
        require(np.array_equal(block["read"], block["t"] != (250 if r["hold"] else -1)), "missing frame")
        if r["hold"]:
            ref = out[k[:-1] + (False,)][0]
            require(ref["prefix250"] == r["prefix250"], "pre-drop mismatch")
            require(r["drops"] == int(r["ticks"] > 250), "drop count")
        else:
            require(r["drops"] == 0, "unexpected drop")
        out[k] = r, block
    require(len(machines) == 16 and offset == len(frames), "incomplete")
    return out, end


def first(t, mask):
    return int(t[mask][0]) if np.any(mask) else None


def signed(d, signal, use):
    t, p = d["t"], d[signal]
    early = (t >= 250) & (t < 270) & use
    late = (t >= 270) & use
    f = first(t, early & (p >= 4))
    b = first(t, late & (p <= -8))
    return dict(front_t=f, rear_t=b, front=f is not None, rear=b is not None,
                reverse=f is not None and b is not None,
                peak=float(p[early].max()) if early.any() else None,
                peak_t=int(t[early][p[early].argmax()]) if early.any() else None,
                trough=float(p[late].min()) if late.any() else None,
                trough_t=int(t[late][p[late].argmin()]) if late.any() else None)


def detail(r, d):
    t = d["t"]
    final = r["ticks"] - 1
    t10 = r["first10"]
    post = t >= 250
    available = d["read"] == 1
    if t10 is not None and t10 >= 250:
        require(first(t, d["tilt"] >= 10.) == t10, "mismatch in first10")
    f = r["fall"]
    late = t10 is not None and t10 >= 250
    steady = False
    if r["ticks"] == 350 and not f and not r["refused"]:
        movement = np.hypot(d["x"][-25:] - d["x"][-26], d["y"][-25:] - d["y"][-26])
        steady = bool(max(d["tilt"][-25:]) <= 4 and movement.max() <= .010 and
                      min(d["left_n"][-25:]) >= .2 and min(d["right_n"][-25:]) >= .2)
    row = {k: r[k] for k in (*FIELDS, "family", "voltage", "drop", "voltage_mean", "voltage_min",
                             "raw_voltage_min", "clamped", "substeps", "ticks", "success", "fall",
                             "first10", "refused", "drops", "hold_frame", "tilt", "stop_mm", "slip_mm",
                             "power_proxy", "over_ticks", "trajectory")}
    row.update(
        hard=" ".join(r["hard"]), errors=" ".join(r["errors"]),
        fault=bool(r["hard"]), fail_t=final if f else None,
        phase=("pre" if final < 250 else "early" if final < 270 else "late") if f else "",
        pre_fall=f and final < 250, stop_fall=f and final >= 250, pre10_then_fall=f and final >= 250 and
        t10 is not None and t10 < 250, late10=late, late10_fall=late and f,
        stop_applied=first(t, post & available), early_samples=int(((t < 270) & post & available).sum()),
        late_samples=int(((t >= 270) & available).sum()), steady=steady, late10_steady=late and steady,
        post_peak=float(d["tilt"][post].max()) if post.any() else None,
        pitch249=float(d["pitch_end"][0]) if len(t) else None,
        post_V_min=float(d["V"][post].min()) if post.any() else None,
        post_clamp=int(d["clamped"][post].sum()), post_frames=int(post.sum()))
    if r["drops"]:
        require(d["target_step_rad"][t == 250].item() == 0., "unexpected target change")
    for prefix, field in (("sensor", "pitch_sensed"), ("before", "pitch_start"),
                          ("truth", "pitch_end"), ("fresh", "pitch_unfiltered")):
        response = signed(d, field, available if prefix == "sensor" else np.ones(len(t), bool))
        row.update({prefix+"_"+k: value for k, value in response.items()})
    row["front_steady"] = row["sensor_front"] and steady
    row["reverse_steady"] = row["sensor_reverse"] and steady
    row["sensor_only"] = row["sensor_reverse"] and not row["truth_reverse"]
    row["truth_only"] = row["truth_reverse"] and not row["sensor_reverse"]
    row["sensor_before10"] = (row["sensor_reverse"] and t10 is not None and row["sensor_rear_t"] < t10)
    return row


def med(rows, name):
    values = [r[name] for r in rows if r[name] is not None]
    return float(np.median(values)) if values else None


def count(rows):
    fields = ("fall", "success", "fault", "refused", "pre_fall", "stop_fall", "pre10_then_fall",
              "late10", "late10_fall", "steady", "late10_steady", "front_steady", "reverse_steady",
              "drops", "sensor_front", "sensor_rear", "sensor_reverse", "truth_reverse",
              "before_reverse", "fresh_reverse", "sensor_only", "truth_only", "sensor_before10")
    substeps = sum(r["substeps"] for r in rows)
    post = 4 * sum(r["post_frames"] for r in rows)
    return dict(n=len(rows), machines=len({r["seed"] for r in rows}),
                early_seen=sum(r["early_samples"] > 0 for r in rows),
                late_seen=sum(r["late_samples"] > 0 for r in rows),
                complete=sum(r["ticks"] == 350 for r in rows),
                **{k: sum(int(r[k]) for r in rows) for k in fields},
                clamped_pct=100 * sum(r["clamped"] for r in rows)/substeps if substeps else None,
                post_clamped_pct=100 * sum(r["post_clamp"] for r in rows)/post if post else None,
                **{"mid_"+k: med(rows, k) for k in ("sensor_peak", "sensor_trough", "truth_peak",
                                                     "truth_trough", "post_peak", "stop_mm",
                                                     "voltage_mean", "raw_voltage_min")})


def sections(rows):
    groups = defaultdict(list)
    for r in rows:
        phase = "hold" if r["hold"] else "median3" if r["median3"] else "raw"
        for ground in (r["kind"], "all"):
            groups[ground, r["task"], phase, r["supply"], r["imu"], r["lag"]].append(r)
    for (kind, task, phase, supply, imu, lag), members in sorted(groups.items()):
        yield dict(kind=kind, task=task, arm=phase, supply=supply, imu=imu, lag=lag, **count(members))


def diagnostic(rows):
    cohorts = defaultdict(list)
    for r in rows:
        level = "hold" if r["hold"] else "median3" if r["median3"] else r["supply"]
        labels = ["all", *[k for k in ("late10_fall", "success", "stop_fall", "pre10_then_fall",
                                       "late10_steady", "sensor_reverse", "sensor_front", "steady") if r[k]]]
        for label in labels:
            for ground in (r["kind"], "all"):
                cohorts[r["task"], level, ground, label].append(r)
    for (task, level, kind, label), items in sorted(cohorts.items()):
        yield dict(task=task, arm=level, kind=kind, subset=label, **count(items))
