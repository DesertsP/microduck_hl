"""Stream only completed schedule entries and verify every target before archiving.
Run on an existing output. No vault access, scoring, replay or seed selection."""
import argparse
import hashlib
import json
import time
from collections import Counter
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from .suite import check_trace
from .simulator import END


def run(key, workers, follow):
    root = Path("runs") / key
    design = (root / "design.json").read_bytes()
    jobs = json.loads(design)["cases"]
    h = hashlib.sha256()
    n = Counter()
    folder = root / "traces"

    def verify(item):
        case, actor, line = item
        row = json.loads(line)
        assert row["schedule"] == case["id"] and row["policy"] == actor
        assert (row["seed"],row["group"],row["family"]) == (case["seed"],case["group"],case["family"])
        assert row["file"] == case["id"]+"_"+actor+".bin"
        file = folder / row["file"]
        check_trace(file, row)
        return row["task"], row["replacements"], file.stat().st_size

    def finished():
        return (root / "summary.json").exists() or (Path("experiment01/receipts")/(key+".end.json")).exists()

    with ThreadPoolExecutor(workers) as pool, (root / "stats.jsonl").open("rb") as f:
        todo = []
        for idx, case in enumerate(jobs):
            for actor in case["policies"]:
                while True:
                    pos = f.tell()
                    b = f.readline()
                    if b.endswith(b"\n"):
                        break
                    if not follow or finished() or time.time() >= END - 2:
                        raise ValueError(("missing",idx,actor))
                    f.seek(pos)
                    time.sleep(2)
                h.update(b)
                todo.append((case,actor,b))
            if len(todo) >= 256 or idx == len(jobs)-1:
                for task, replaced, size in pool.map(verify,todo):
                    n[task] += 1
                    n["rows"] += 1
                    n["changes"] += replaced
                    n["bytes"] += size
                todo.clear()
        while follow and not finished() and time.time() < END - 2:
            time.sleep(1)
        assert not f.read() and (root / "summary.json").exists()
        assert n["rows"] == sum(1 for p in folder.glob("*.bin"))
    result=dict(key=key,design=hashlib.sha256(design).hexdigest(),stats=h.hexdigest(),counts=n)
    print(result)
    with (Path("experiment01/evidence") / ("traces_"+key+".json")).open("x") as f:
        json.dump(result,f,indent=2)


if __name__=="__main__":
    if not __debug__:
        raise RuntimeError("enable assertions")
    ap=argparse.ArgumentParser()
    ap.add_argument("key")
    ap.add_argument("--workers",type=int,default=3)
    ap.add_argument("--follow",action="store_true")
    run(**vars(ap.parse_args()))
