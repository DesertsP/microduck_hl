"""Recount the project README comparisons from archived trials (stdlib only)."""
from collections import Counter, defaultdict
from pathlib import Path
from statistics import median, quantiles
import gzip
import json

ROOT = Path(__file__).resolve().parents[1]


def read(pattern):
    for path in sorted(ROOT.glob(pattern)):
        with gzip.open(path, "rb") as stream:
            yield from map(json.loads, stream)


def p95(values):
    return round(1000 * quantiles(values, n=100, method="inclusive")[94], 3)


def rate(count, total):
    pct = "100%" if count == total else f"{100 * count / total:.2f}%"
    return f"{count}/{total} ({pct})"


def core():
    groups = defaultdict(list)
    for r in read("research/experiment01/checkpoints/formal01/data/official01/stats.jsonl.gz"):
        if r["group"] in ("stand", "cycle", "short20", "long20") and r["policy"] in ("execution", "code"):
            groups[r["group"], r["policy"]].append(r)
    for task in ("stand", "cycle", "short20", "long20"):
        a, b = (groups[task, k] for k in ("code", "execution"))
        assert len(a) == len(b) == len({r["pair"] for r in a}) == 1024
        assert {r["pair"] for r in a} == {r["pair"] for r in b}
        for rows in (a, b):
            print(task, "Code Policy" if rows is a else "NN Policy", "falls", sum("fall" in r["hard"] for r in rows))
            failures = Counter()
            for r in rows:
                why = (set(r["hard"]) - {"limit"}) | set(r["errors"])
                if task == "stand":
                    why.discard("slide")
                    if max(r["foot_net"]) > .05:
                        why.add("foot_net")
                elif task == "cycle":
                    why.discard("p95")
                    if r.get("stop95", 1) > .04:
                        why.add("stop95")
                elif task == "long20":
                    why.discard("lateral")
                    if r["peak_lateral"] > .5:
                        why.add("lateral")
                failures[tuple(sorted(why))] += 1
            print("  V2 (empty tuple = pass):", failures)
            if task == "stand":
                print("  full, recovered all, foot >50mm, drift >50mm:",
                      sum(r["ticks"] == 30000 for r in rows), sum(r["recovered"] == 60 for r in rows),
                      sum(max(r["foot_net"]) > .05 for r in rows), sum(r["peak_displacement"] > .05 for r in rows))
            if task == "cycle":
                print("  complete, median P95 (mm):", sum("truncated" not in r["errors"] for r in rows),
                      median(r["stop95"]*1000 for r in rows if "truncated" not in r["errors"]))
            if task == "short20":
                print("  lateral, stop P95 (mm):", p95(abs(r["dy"]) for r in rows), p95(r["stop"] for r in rows))
            if task == "long20":
                print("  complete:", sum("travel_s" in r for r in rows))


def seated():
    # Match on trial conditions and the approach before sitting, not the pose at rise.
    code = {tuple(k): r["candidate"] for k, r in read("research/sit/confirm6/stats.gz")}
    nn = {tuple(k): r for k, r in read("research/sit/nnconfirm6/stats.gz")}
    assert len(code) == 2688 and code.keys() == nn.keys()
    assert all(code[k]["prepare_hash"] == nn[k]["prepare_hash"] for k in nn)
    for name, trials in zip(NAMES, (code, nn)):
        rows = trials.values()
        done = sum(not r["fall"] and not r["refused"] and not r["errors"] and r["resumed"]
                   for r in rows)  # sit/north.py
        early = sum(r["fall_tick"] is not None and r["fall_tick"] < 0 for r in rows)
        print(name, "seat: falls, before rise, completed", rate(sum(r["fall"] for r in rows), len(rows)), early, done)


def recovery():
    # The archived task flags come from fusion/events.py. See fusion/audit.py for column order.
    motion = [(k, g) for (_, k), g in read("research/fusion/evidence/short*.gz")
              if k[1] not in ("stop", "stand") and k[-1] > 0]
    assert len(motion) == 27216
    rows = [(job[-1], g) for (_, job), g in read("research/fusion/evidence/long*.gz")
            if job[-1] in ("live", "again", "cancel", "halt")]
    assert len(rows) == 4032
    common = [g for tag, g in rows if tag == "live" and all(g[j]["fall"] >= 0 for j in (0, 1, 3))]
    assert len(common) == 717
    forks = [g for _, g in read("research/fusion/evidence/fork.gz") if g]
    assert len(forks) == 252
    for name, i, branch in zip(NAMES, (1, 3), (1, 2)):
        print(name, "motion: falls, before push", rate(sum(g[i]["fall"] for k, g in motion), len(motion)),
              sum(0 <= g[i]["at"] < k[3] or 0 <= g[i]["at5"] < 4*k[3] for k, g in motion))
        a = [g[i] for _, g in rows]
        f = [r for r in a if r["fall"] >= 0]
        u = [r for r in f if r["stable"] >= 0]
        print("  tasks", rate(sum(r["north"] for r in a), len(a)),
              "upright", len(u), "/", len(f), "median seconds",
              median(r["stable"] - r["fall"] for r in u) * .02)
        print("  resumed (live and again)", Counter(r["continued"] for r in f if r["continued"] is not None))
        print("  resumed (shared falls, live only)", rate(sum(g[i]["continued"] for g in common), len(common)))
        single = [g[i] for t, g in rows if t != "again" and g[i]["fall"] >= 0 and g[i]["stable"] >= 0]
        print("  repeat without second push", sum(r["relapse"] >= 0 for r in single), "/", len(single))
        times = [g[branch]["seconds"] for g in forks if g[branch]["seconds"] is not None]
        print("  matched start: upright", rate(len(times), len(forks)), "median seconds", round(median(times), 3))


NAMES = ("Code Policy", "NN Policy")
if __name__ == "__main__":
    core()
    seated()
    recovery()
