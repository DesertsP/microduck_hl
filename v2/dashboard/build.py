"""Build the offline view from verified full frozen records, never from screen data."""
import argparse
from collections import Counter
import json
from pathlib import Path

from v2 import check
from v2.summary.evidence import KINDS, TASKS, SUITES, read_all

HERE = Path(__file__).resolve().parent
V2 = HERE.parent
ACTORS = ("code", "S29H", "export", "execution")


def data():
    paths = dict(zip(SUITES, [V2 / "evidence" / ("final_" + n)
                              for n in ("main", "stress", "forward")], strict=True))
    suites, meta = read_all(paths, ACTORS[1], V2 / "final/freeze.json")
    manifest = json.loads((V2 / "result/manifest.json").read_bytes())
    for key, value in meta.items():
        check.require(manifest[key] == value, f"different {key}")
    for key in SUITES:
        check.require(check.audit(suites[key], ACTORS[1])["counts"] == manifest["gates"][key]["counts"],
                      f"{key} changed")
    rows, details = [], []
    for (machine, task, ground, _), g in suites["main"].items():
        a, b = g["code"], g[ACTORS[1]]
        pair = check.pair(a, b)
        check.require(0 <= a["family"] < 4, "unexpected machine family")
        # One row per physical condition. No independent-draw assumption.
        row = [machine, KINDS.index(ground), TASKS.index(task), a["family"], a["imu"], a["lag"]]
        for actor in ACTORS:
            r = g[actor]
            row += [int(r["success"]), int(r["fall"]), int(bool(r["hard"])),
                    int(r["over_ticks"] > 0), int(r.get("cross_complete", False))]
        row += [pair[k] for k in ("rescued", "full_rescue", "new_fall", "new_hard", "gained",
                                  "lost", "changed", "protected", "new_jump")]
        if pair["changed"] or pair["new_hard"] or pair["new_jump"] or pair["protected"]:
            def desc(r):
                return "通过" if r["success"] else " / ".join(dict.fromkeys(r["hard"] + r["errors"]))
            details.append([desc(a), desc(b), b["first_trigger"], round(a["slip_mm"], 1),
                            round(b["slip_mm"], 1), a["steps"], b["steps"]])
            row.append(len(details) - 1)
        else:
            row.append(-1)
        rows.append(row)
    check.require(len(rows) == 4480 and len({x[0] for x in rows}) == 128, "expected complete grid")
    check.require(Counter(x[1] for x in rows) == Counter({k: 640 for k in range(7)}), "surface count")
    return dict(rows=rows, details=details, digest=meta["inputs"]["main"]["stats_sha256"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check", action="store_true")
    options = p.parse_args()
    raw = data()
    template = (HERE / "template.html").read_text(encoding="utf-8")
    check.require(template.count("/*DATA*/") == 1, "template error")
    payload = json.dumps(raw, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    result = template.replace("/*DATA*/", payload.replace("<", r"\u003c")).encode("utf-8")
    path = HERE / "index.html"
    if options.check:
        check.require(path.read_bytes() == result, "dashboard mismatch")
    else:
        with path.open("xb") as out:
            out.write(result)
    print("Dashboard", len(raw["rows"]), "pairs", len(raw["details"]), "differences", check.digest(result))


if __name__ == "__main__":
    main()
