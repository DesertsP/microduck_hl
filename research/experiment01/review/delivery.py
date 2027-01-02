"""Rebuild the two post-disclosure analyses from archived records only.

Run with python -I -S experiment01/review/delivery.py in a checkout with LF files.
No local runs, native library, Git metadata or simulation dependencies needed.
"""
from collections import Counter, defaultdict
import gzip
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from urllib.parse import unquote


def links():
    root = Path("experiment01")
    docs = [Path("README.md"), *Path().glob("CHALLENGE*.md"),
            *Path("docs").glob("*.md"), *root.glob("*.md"),
            *(root/"evidence").glob("*.md")]
    n = 0
    for source in docs:
        for url in re.findall(r'\]\(([^)]+)\)', source.read_text(encoding="utf8")):
            if url.startswith(("https://","http://","#","mailto:")):
                continue
            target = source.parent / unquote(url.split("#")[0])
            assert target.exists(), (source, url)
            n += 1
    return dict(documents=len(docs), local_links=n)


def paired(path):
    groups = defaultdict(dict)
    affected = defaultdict(set)
    falls = Counter()
    rows = Counter()
    with path.open("rb") as f:
        for line in f:
            r = json.loads(line)
            seed, pol = r["seed"], r["policy"]
            key = (seed, r["task"], r["world"], r["pair"], r.get("forced30", False))
            assert pol not in groups[key], key
            groups[key][pol] = (r["family"], r["delay"], r["imu"], r["vx"], r["cmd"], r["offset"])
            rows[seed, pol] += 1
            falls[pol] += int(r["fall"])
            if r["fall"]:
                affected[pol].add(seed)
    policies = {"8","code","execution","export"}
    assert rows == Counter({(s,p):39 for s in range(729000,729192) for p in policies})
    for k,g in groups.items():
        assert g.keys()==policies and all(v==g["code"] for v in g.values()), k
    assert falls=={"code":52, "8":57, "export":0, "execution":1}
    return dict(pairs=len(groups), records=sum(rows.values()), falls=falls,
                affected={p:len(affected[p]) for p in sorted(policies)})


def audit(tmp):
    assert __debug__
    report = links()
    report["index"] = json.loads(subprocess.check_output(
        [sys.executable, "-I", "-S", "experiment01/review/index_check.py"]))
    root = Path("experiment01")
    def copy(rel):
        src, dst = root/rel, tmp/root/rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src,dst)
    for rel in ["__init__.py", "review/v2_compare.py", "review/timing_report.py",
                "review/rescue_report.py", "evidence/traces_official01.json",
                "evidence/official01_walk.json", "evidence/official01_actions.json",
                "evidence/official01_limits.csv","checkpoints/formal01/data/official01/stats.jsonl.gz"]:
        copy(rel)
    def run(*args):
        return subprocess.check_output([sys.executable,"-B","-S","-X","utf8",*args],cwd=tmp)
    run("-I","experiment01/review/v2_compare.py","--output","v2.md")
    v2=(tmp/"v2.md").read_bytes()
    assert v2==(root/"V2_COMPARISON.md").read_bytes()
    report["v2_sha256"]=hashlib.sha256(v2).hexdigest()
    for n in range(34,38):
        folder=root/"checkpoints"/f"h{n}"
        for rel,h in json.loads((folder/"manifest.json").read_bytes())["files"].items():
            dst=tmp/"runs"/rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            with gzip.open(folder/"data"/(rel+".gz"),"rb") as f, dst.open("xb") as out:
                shutil.copyfileobj(f,out)
            with dst.open("rb") as f:
                assert hashlib.file_digest(f,"sha256").hexdigest()==h, rel
    report["holdout"]=paired(tmp/"runs/rescueCheck/stats.jsonl")
    report["rescue_groups"]=int(run("-m","experiment01.review.rescue_report"))
    data=(tmp/root/"evidence/rescue.csv").read_bytes()
    assert data==(root/"evidence/rescue.csv").read_bytes()
    report["rescue_sha256"]=hashlib.sha256(data).hexdigest()
    return report


if __name__=="__main__":
    with tempfile.TemporaryDirectory(prefix="duck-review-") as folder:
        print(json.dumps(audit(Path(folder)),indent=1,sort_keys=True))
