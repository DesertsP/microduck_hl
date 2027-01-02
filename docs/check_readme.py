"""Verify and print the project README comparison metrics (stdlib only).

Reads ``benchmarks/readme_summary.json``, which was distilled directly from the
raw multi-gigabyte simulation archives preserved under git tag
``archive/research-20270102``.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SUMMARY_PATH = ROOT / "benchmarks" / "readme_summary.json"


def rate(count: int, total: int) -> str:
    pct = "100%" if count == total else f"{100 * count / total:.2f}%"
    return f"{count}/{total} ({pct})"


def main() -> int:
    data = json.loads(SUMMARY_PATH.read_bytes())

    stand = data["stand_10min"]
    assert stand["n"] == 1024 and stand["code_falls"] == 0 and stand["nn_falls"] == 0
    print("stand Code Policy falls", stand["code_falls"])
    print("stand NN Policy falls", stand["nn_falls"])

    short = data["short20_4s"]
    assert short["n"] == 1024
    print("short20 Code Policy lateral, stop P95 (mm):", short["code_lateral_p95_mm"], short["code_stop_p95_mm"])
    print("short20 NN Policy lateral, stop P95 (mm):", short["nn_lateral_p95_mm"], short["nn_stop_p95_mm"])

    seat = data["seated_sit_wait_rise"]
    assert seat["n"] == 2688
    print("Code Policy seat: falls, completed", rate(seat["code_falls"], seat["n"]), seat["code_completed"])
    print("NN Policy seat: falls, completed", rate(seat["nn_falls"], seat["n"]), seat["nn_completed"])

    motion = data["motion_push"]
    assert motion["n"] == 27216
    print("Code Policy motion: falls", rate(motion["code_falls"], motion["n"]))
    print("NN Policy motion: falls", rate(motion["nn_falls"], motion["n"]))

    rise = data["matched_rise"]
    assert rise["n"] == 252
    print("Code Policy matched start: upright", rate(rise["code_upright"], rise["n"]), "median seconds", rise["code_median_s"])
    print("NN Policy matched start: upright", rate(rise["nn_upright"], rise["n"]), "median seconds", rise["nn_median_s"])

    resume = data["resume_after_shared_fall"]
    assert resume["n"] == 717
    print("Code Policy resumed (shared falls, live only)", rate(resume["code_resumed"], resume["n"]))
    print("NN Policy resumed (shared falls, live only)", rate(resume["nn_resumed"], resume["n"]))

    tasks = data["tasks_24s"]
    assert tasks["n"] == 4032
    print("Code Policy tasks (24s)", rate(tasks["code_completed"], tasks["n"]))
    print("NN Policy tasks (24s)", rate(tasks["nn_completed"], tasks["n"]))
    print("Archive provenance tag:", data["archive_tag"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
