"""Read-only paired slip sensitivity on the four completed S29H archives.

Verify: python -B -m v2.slip.scenario.frozen_review
This module never imports a physics engine, controller, or neural runtime.
"""
import argparse
from collections import Counter, defaultdict
import csv
from io import StringIO
import json
from statistics import median

from terrain.gate import require
from v2.check import digest
from v2.qualification_review import inputs
from v2.qualification_review.review import Panel
from v2.regress import audit
from v2.summary.evidence import read_all, SUITES
from .review import band, HERE, V2

LEVELS = {"raw50": 50, "grade100": 100, "without_slide": float("inf")}
ACTOR = "S29H"
LABEL = {"code": "q09", ACTOR: ACTOR, "export": "export", "execution": "execution"}


def archives():
    path = V2 / "final/freeze.json"
    lock, sha = inputs.read_freeze(path)
    require(lock["actor"] == ACTOR and lock["protocol"] == digest((V2 / "PROTOCOL.md").read_bytes()),
            "wrong actor or protocol")
    folders = [V2 / "evidence" / inputs.FINAL_NAMES[k] for k in SUITES]
    reg = V2 / "regress/evidence/final"
    bundle = inputs.bundle([*folders, reg], lock, sha, reg_count=32)
    panels, meta = read_all(dict(zip(SUITES, folders)), ACTOR, path)
    audit.verify(reg)
    for _, case, (a, b), di in audit.records(reg, bundle.design["regress"]):
        panels.setdefault(case[0], {})[tuple(case)] = {"code": a, ACTOR: b}
    require(di.hexdigest() == bundle.end["regress"]["sha256"], "regression mismatch")
    ref = audit.load((V2 / "independent_audit/review.json").read_bytes())
    saved, = [s for s in ref["sets"] if s["stage"] == "frozen"]
    require(ref["freeze"]["freeze_sha256"] == sha and saved["files"] == bundle.records
            and saved["controller"] == meta["controller"] == lock["source"]
            and saved["panels"].keys() == panels.keys(), "frozen records mismatch")
    return panels, saved["panels"]


def mm(r):
    return r["walk_slip_mm"] if "panel" in r else r["slip_mm"]


def adjusted(r, ceiling):
    """Independent view only. Never relabel a fall or remove a motion error."""
    x = mm(r)
    grade = band(x)
    seat = r.get("panel") == "rise"
    is_slide = "walk_slide" in r["audit_hard"] if seat else "slide" in r["hard"]
    require(is_slide == (grade >= 2), "unrecognized raw slide condition")
    if not (50 < x <= ceiling):
        return r
    s = dict(r)
    if seat:
        s["audit_hard"] = [f for f in r["audit_hard"] if f != "walk_slide"]
    else:
        s["hard"] = [f for f in r["hard"] if f != "slide"]
        s["success"] = not (s["hard"] or s["errors"] or s["refused"] or s["fall"] or s.get("audit_hard"))
    if "cross_complete" in r:
        side = r["ended_on_target"] if "panel" in r else r["ended_across"]
        s["cross_complete"] = bool(s["success"] and r["ordered"] and r["after_steps"] and side)
    if r.get("advanced30") is not None:
        s["advanced30"] = bool(s["success"] and r["peak_y"] <= .30)
    return s


def counts(panel, surface, name, rows):
    bands = Counter(band(mm(r)) for r in rows)
    cols = ("excellent", "pass_band", "penalty", "major_review", "severe")
    complete = all("over_ticks" in r for r in rows)
    return dict(panel=panel, ground=surface, actor=LABEL[name], n=len(rows),
                falls=sum(r["fall"] for r in rows), refusals=sum(r["refused"] for r in rows),
                truncated=sum("truncated" in r["errors"] for r in rows),
                no_lift=sum("no_lift" in r["hard"] for r in rows),
                steps_fail=sum("steps" in r["errors"] for r in rows),
                limit=sum("limit" in r["hard"] for r in rows),
                limit_frames=sum(r["over_ticks"] for r in rows) if complete else None,
                max_excess_rad=max(r["excess"] for r in rows) if complete else None,
                **{c: bands[i] for i, c in enumerate(cols)}, max_mm=max(map(mm, rows)),
                **{method: sum(adjusted(r, mx)["success"] for r in rows)
                   for method, mx in LEVELS.items()})


def event(panel, name, r, a):
    t = r["task"]
    straight = str(t).startswith("short")
    complete = straight and r["ticks"] == 350
    command = int(t[-2:]) * .04 if straight else r.get("commanded_m")
    progress = r["dx"] if complete else r.get("back_m")
    grade = adjusted(r, 100)
    return dict(panel=panel, actor=LABEL[name], seed=r["seed"], task=t, kind=r["kind"], stress=r["stress"],
                q09_fell=int(a["fall"]), q09_original_pass=int(a["success"]), q09_mm=mm(a),
                q09_trajectory=a["trajectory"], trajectory=r["trajectory"],
                slip_mm=mm(r), fell=int(r["fall"]), raw50=int(r["success"]),
                grade100=int(grade["success"]), without_slide=int(adjusted(r, float("inf"))["success"]),
                ticks=r["ticks"], steps_full=r.get("steps"), swaps_backward=r.get("swaps"),
                short_or_reverse_request_m=command, short_or_reverse_progress_m=progress,
                stop_mm=r.get("stop_mm"), hard_after_grading="|".join(grade["hard"] + grade.get("audit_hard", [])),
                errors="|".join(r["errors"]))


def compare(panel, groups, before, after, method, original=None):
    summary = Panel(panel)
    for k, g in groups.items():
        a, b = (adjusted(g[who], LEVELS[method]) for who in (before, after))
        summary.record(k, a, b)
    result = summary.result()
    if original is not None:
        require(all(result[key] == original[key] for key in result), f"{panel} original audit")
    for surface, c in {"all": result["totals"], **result["surfaces"]}.items():
        # Keep the original wood cohort reported under every set of rules.
        protected = [g for g in groups.values() if g["code"]["kind"] == "wood" and g["code"]["success"]
                     and surface in ("wood", "all")] if before == "code" else []
        equal = sum(g[before]["trajectory"] == g[after]["trajectory"] for g in protected)
        fields = ("n", "base_pass", "passed", "gained", "lost", "base_fall", "fall", "new_fall",
                  "rescued", "full_rescue", "new_hard", "new_jump", "base_slide", "slide", "new_slide",
                  "removed_slide", "base_cross", "cross", "cross_lost", "pass_declined", "cross_declined",
                  "wood_eligible", "wood_equal")
        yield dict(panel=panel, ground=surface, before=LABEL[before], after=LABEL[after], method=method,
                   **{k: c[k] for k in fields}, original_q09_wood=len(protected) if before == "code" else None,
                   original_q09_wood_equal=equal if before == "code" else None,
                   panel_protected=(result["protected"] and equal == len(protected))
                   if before == "code" and surface == "all" else None)


def motion(profile, rows):
    for task in ("short14", "short20", "short30"):
        direct = [r for r in rows if r["task"] == task]
        done = [r for r in direct if r["ticks"] == 350]
        require(len(direct) == 896 and all((r["ticks"] == 350) == ("truncated" not in r["errors"])
                                           for r in direct), "short window")
        yield dict(actor=LABEL[profile], task=task, n=len(direct), full_length=len(done),
                   request_mps=int(task[-2:]) / 100, median_dx_over_4_mps=median(r["dx"] / 4 for r in done),
                   distance_fail=sum("distance" in r["errors"] for r in direct),
                   steps_fail=sum("steps" in r["errors"] for r in direct))


def limits(profile, rows):
    joints = json.loads((V2.parent / "sim/physics.json").read_bytes())["runtime_joint_order"]
    require(len(joints) == 14 and all(len(r["request_peak"]) == 14
            and max(r["request_peak"]) == r["excess"]
            and (r["excess"] > 1e-7) == ("limit" in r["hard"]) for r in rows), "request peaks")
    for i, joint in enumerate(joints):
        peak = max(rows, key=lambda r: r["request_peak"][i])
        x = peak["request_peak"][i]
        yield dict(actor=LABEL[profile], axis=i, joint=joint, n=len(rows),
                   over=sum(r["request_peak"][i] > 1e-7 for r in rows), peak_excess_rad=x,
                   peak_seed=peak["seed"] if x > 1e-7 else None,
                   peak_task=peak["task"] if x > 1e-7 else None,
                   peak_kind=peak["kind"] if x > 1e-7 else None)


def table(rows):
    buf = StringIO(newline="")
    writer = csv.DictWriter(buf, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return buf.getvalue().encode("utf8")


def build():
    panels, saved = archives()
    out = defaultdict(list)
    totals = {"code": [], ACTOR: []}
    for panel, groups in panels.items():
        for name in next(iter(groups.values())):
            rows = [g[name] for g in groups.values()]
            if name in totals:
                totals[name].extend(rows)
            if panel == "main":
                out["motion"].extend(motion(name, rows))
                out["limits"].extend(limits(name, rows))
            surfaces = sorted({r["kind"] for r in rows})
            for surface in ("all", *surfaces):
                part = rows if surface == "all" else [r for r in rows if r["kind"] == surface]
                out["counts"].append(counts(panel, surface, name, part))
            for g in groups.values():
                a, r = g["code"], g[name]
                if mm(r) > 50 or (name == ACTOR and (r["fall"] != a["fall"]
                                                      or r["success"] != a["success"])):
                    out["events"].append(event(panel, name, r, a))
        for label in LEVELS:
            out["pairs"].extend(compare(panel, groups, "code", ACTOR, label,
                                        saved[panel] if label == "raw50" else None))
            if panel == "main":
                for ref in ("export", "execution"):
                    out["pairs"].extend(compare(panel, groups, ref, ACTOR, label))
    for name, rows in totals.items():
        require(len(rows) == 9720, "incomplete S29H pairs")
        out["counts"].append(counts("all", "all", name, rows))
    return {"frozen_" + key + ".csv": table(rows) for key, rows in out.items()}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--create", action="store_true", help="only when outputs do not exist")
    args = cli.parse_args()
    files = build()
    if args.create:
        require(not any((HERE / f).exists() for f in files), "outputs already exist")
    for filename, data in files.items():
        path = HERE / filename
        if args.create:
            with path.open("xb") as f:
                f.write(data)
        else:
            require(path.read_bytes() == data, f"mismatch {filename}")
        print(filename, digest(data))
