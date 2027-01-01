"""Verify the append-only evidence and registry on a clean export or original host.
For receipt and record verification on the experiment host, use --local.
"""
import argparse, csv, gzip, hashlib, json, re, subprocess
from collections import Counter
from pathlib import Path


def sha(path,compressed=False):
    with (gzip.open(path,"rb") if compressed else path.open("rb")) as f:
        return hashlib.file_digest(f,"sha256").hexdigest()


def check(local):
    root=Path("experiment01")
    assert __debug__
    with (root/"EXPERIMENT_REGISTRY.csv").open(encoding="utf-8-sig",newline="") as f:
        header,*rows=csv.reader(f)
    keys=set()
    checkpoints={}
    raw={}
    for p in sorted((root/"checkpoints").glob("*/manifest.json")):
        z=json.loads(p.read_bytes())
        for rel,h in z["files"].items():
            assert (p.parent/"data"/(rel+".gz")).is_file(),rel
            assert raw.setdefault("runs/"+rel,h)==h,rel
        checkpoints[p.parent.name]=z["commit"]
    raw["runs/local01.jsonl"]=sha(root/"evidence/local01.jsonl.gz",True)
    total=Counter()
    receipts=set()
    missing=[]
    for r in rows:
        assert len(r)==len(header)==27
        k=r[0]
        assert k not in keys and r[1] not in ("运行中","排队"),k
        keys.add(k)
        assert len(r[-1])==64 and "vault" not in r[19],k
        if r[9]=="启动回执":
            start=json.loads((root/"receipts"/(k+".start.json")).read_bytes())
            end=json.loads((root/"receipts"/(k+".end.json")).read_bytes())
            assert r[10:12]==[start["branch"],start["commit"]],k
            # The CSV and invocation receipts are historical evidence.
            assert "experiment01."+start["command"] in r[8].replace("night01.", "experiment01.", 1),k
            assert start["time"]<=end["time"],k
            receipts.add(k)
        if r[7]!="lab":
            module = r[7].replace("night01.", "experiment01.", 1)
            assert Path(*module.split(".")).with_suffix(".py").is_file(),k
        for a in r[20].split():
            # Runs are restored on demand. Check the archived summary even on a clean export.
            if a.startswith("runs/"):
                assert a in raw,a
                if local:
                    assert sha(Path(a))==raw[a],a
            else:
                assert Path(a.replace("night01/", "experiment01/", 1)).is_file(),a
        for n in r[21].split():
            assert n in checkpoints,n
        if r[19] in raw:
            assert r[-1]==raw[r[19]],(r[19],r[-1],raw[r[19]])
        else:
            missing.append(k)
        if local:
            assert sha(Path(r[19]))==r[-1],k
        if r[2]!="挑战前" and r[16].isdigit():
            if r[17].startswith("仿真回合"):
                total[r[2]]+=int(r[16])
            elif r[17].startswith("采样场景"):
                total["separate_sampling"]+=int(r[16])
    assert missing==["teach-30000"],missing
    assert receipts=={p.name.split('.')[0] for p in (root/"receipts").glob("*.start.json")}
    assert receipts=={p.name.split('.')[0] for p in (root/"receipts").glob("*.end.json")}
    links=0
    for p in [Path("README.md"),*root.glob("*.md"),*(root/"evidence").glob("*.md")]:
        for url in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding="utf-8")):
            if not url.startswith(("https://","http://","#")):
                assert (p.parent/url.split("#")[0]).exists(),(p,url)
                links+=1
    if local:
        commits=sorted({r[11] for r in rows if len(r[11])==40}|set(checkpoints.values()))
        out=subprocess.check_output(["git","cat-file","--batch-check=%(objecttype)"],input=("\n".join(commits)+"\n").encode())
        assert out.splitlines()==[b"commit"]*len(commits)
        intended=set()
        for item in ("stats.jsonl","history.jsonl"):
            found={k for k in keys if (Path('runs')/k/item).is_file()}
            assert all("runs/"+k+"/"+item in raw for k in found),(item,found)
            intended.update(found)
        assert not {p.name for p in Path("runs").iterdir() if p.name not in keys|{"vault","build"} and p.is_dir()
                    and any((p/k).exists() for k in ("stats.jsonl","history.jsonl","rows.jsonl","results.jsonl"))}
    print(json.dumps(dict(local=local,batches=len(rows),outcomes=Counter(r[1] for r in rows),
        before=sum(r[2]=="挑战前" for r in rows),receipts=len(receipts),versions_unknown=sum(r[11]=="未记录" for r in rows),
        checkpoint_count=len(checkpoints),unique_archived_paths=len(raw),archived_primary=len(rows)-len(missing),
        hash_only=missing,links=links,record_counts=total,registry_sha=sha(root/"EXPERIMENT_REGISTRY.csv")),indent=1))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--local",action="store_true")
    check(parser.parse_args().local)
