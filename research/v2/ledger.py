"""Lightweight release cross-check. Use record --check for the full per-case pass."""
import csv
import hashlib
import json
from pathlib import Path
import subprocess
from urllib.parse import unquote
import re

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent


def git(*args):
    return subprocess.check_output(["git","-c","core.quotepath=off",*args],cwd=ROOT)


def read(path):
    return json.loads(path.read_bytes())


def need(condition,item):
    if not condition:
        raise ValueError(item)


def check():
    tracked=set(git("ls-files").decode().splitlines())
    docs=[ROOT/p for p in tracked if (p.startswith("v2/") and p.endswith(".md")) or
          p in ("README.md","README.en.md")]
    n=0
    for page in docs:
        for link in re.findall(r"\]\(([^()\n]+)\)",page.read_text(encoding="utf8")):
            link=unquote(link.split("#")[0])
            if not link or ":" in link:continue
            path=(page.parent/link).resolve()
            if not path.is_relative_to(ROOT):continue
            q=path.relative_to(ROOT).as_posix()
            need(path.exists() and (q in tracked or any(f.startswith(q+"/") for f in tracked)),str(page)+" "+link)
            n+=1
    print("Tracked Markdown and repository links",len(docs),n)
    for name in ("PROTOCOL.md","final/freeze.json","final/knobs.json","final/source.c"):
        need(git("show","v2-stability-freeze:v2/"+name)==(HERE/name).read_bytes(),name)
    source=read(HERE/"final/freeze.json")["source"]
    for folder in ("evidence/final_main","evidence/final_stress","evidence/final_forward",
                   "regress/evidence/final","reversal/locked"):
        need(hashlib.sha256((HERE/folder/"source.c").read_bytes()).hexdigest()==source,folder)
    total=0
    for name,field in (("EXPERIMENT_REGISTRY.csv","new_rollouts"),("a/index.csv","simulations"),("b/index.csv","simulated")):
        with (HERE/name).open(encoding="utf-8-sig") as f:
            rows=list(csv.DictReader(f))
        need(len({r["batch"] for r in rows})==len(rows),name)
        count=sum(int(r[field]) for r in rows)
        print(name,len(rows),count)
        total+=count
        if name=="EXPERIMENT_REGISTRY.csv":
            dev=[r for r in rows if re.match(r"^F[0-9]",r["batch"])]
            need({r["batch"] for r in dev}=={f"F{i:02}" if i!=4 else "F04b" for i in range(1,26)},"missing fall-first experiments")
            print("Fall-first F series (included above)",len(dev),sum(int(r[field]) for r in dev))
            need(sum(int(r[field]) for r in rows if r["stage"]=="frozen")==22432,"formal walk archive")
            for r in rows:
                p=HERE/r["evidence"]
                for part in ("design","complete"):
                    need(hashlib.sha256((p/(part+".json")).read_bytes()).hexdigest()==r[part+"_sha256"],p.name)
                need(read(p/"complete.json")["sha256"]==r["sha256"],p.name)
    reg=[read(p)["episodes"] for p in (HERE/"regress/evidence").glob("*/complete.json") if
         p.relative_to(ROOT).as_posix() in tracked]
    print("Regression summaries",len(reg),sum(reg))
    total+=sum(reg)
    print("Four indexes",total)
    need(read(HERE/"regress/evidence/final/complete.json")["episodes"]==5968,"formal regression")
    for folder in ("reversal/evidence","reversal/locked","interaction/probe","interaction/evidence",
                   "rescue/filters","rescue/followup/filters","rescue/confirm37"):
        r=read(HERE/folder/"complete.json")
        count=r.get("episodes",r.get("cases"))
        print(folder,count)
        total+=count
    print("Indexed physical executions, including repeat development runs and controls",total)
    print("Formal subset",28400,"under one fixed controller",source)


if __name__=="__main__":
    check()
