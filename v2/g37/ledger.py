"""Validate the two RR integrations without compiling or running any physical trial."""
from collections import Counter
from pathlib import Path
import gzip,hashlib,csv,json,subprocess

HERE=Path(__file__).resolve().parent

def require(x,what):
    if not x: raise ValueError(what)

def sha(raw):return hashlib.sha256(raw).hexdigest()

def check():
    seen=set()
    for root,tag,panels,n in (
        (HERE,"g37-joint-freeze",("holdmain","holdstress","holddrive","holdmat"),6992),
        (HERE/"unified","g37-rr01-freeze",("back","main","stresses","forward","continuous"),10552),
        (HERE/"original","g37-main-rr01-freeze",("back","main","stresses","forward","continuous"),10552)):
        lock=json.loads((root/"lock.json").read_bytes())
        src="source.c" if root==HERE else "merged.c"
        for name in ("lock.json",src):
            file=root/name
            data=subprocess.check_output(["git","show",tag+":"+file.relative_to(HERE.parents[1]).as_posix()],cwd=HERE)
            require(data==file.read_bytes(),"release tag drift")
        ids=set()
        total=0
        for name in panels:
            p=root/name
            data=(p/"design.json").read_bytes()
            d=json.loads(data)
            c=json.loads((p/"complete.json").read_bytes())
            require(c["design_sha256"]==sha(data),name)
            require(c["sha256"]==sha(gzip.decompress((p/"stats.jsonl.gz").read_bytes())),name)
            for case in d["cases"]:
                ids.add(case[1] if name=="back" else case[0])
                total+=1
        require(total==n and not ids.intersection(seen),"grid overlap")
        seen.update(ids)
        print(root.name,total,len(ids),sha((root/src).read_bytes())[:12])
        if root==HERE:continue
        parent="G37" if root.name=="original" else "joint"
        with (root/"comparison.csv").open(encoding="utf8") as stream:
            stats={(r["panel"],r["group"],r["parent"]):r for r in csv.DictReader(stream) if r["actor"]=="merged"}
        r=stats["total","all",parent]
        require(int(r["n"])==n,"summary count")
        c=Counter()
        with gzip.open(root/"back/stats.jsonl.gz") as f:
            for case in json.loads((root/"back/design.json").read_bytes())["cases"]:
                a,b,m=[json.loads(f.readline()) for _ in range(3)]
                require((a["actor"],b["actor"],m["actor"])==("code",parent,"merged"),"wrong actors")
                if not m.get("reverse_ticks",0):
                    require(m["trajectory"]==b["trajectory"],"unexpected diff")
                    continue
                panel="switch" if "_" in str(case[2]) else case[0]
                c["pulse"]+=1
                c["changed"]+=int(m["trajectory"]!=b["trajectory"])
                c["gains"]+=int(m["success"])-int(b["success"])
                c[panel+"/"+m["kind"]]+=int(m["success"])-int(b["success"])
                if panel=="switch":c[str(case[2]).split("_")[-1]]+=int(m["success"])-int(b["success"])
        require(c["changed"]==int(r["changed"]) and c["pulse"]==int(r["rr_active"])
                and c["gains"]==int(r["passed"])-int(r["base_pass"]),"unexplained effects")
        print(dict(c))
        for base in ("code",parent):
            a=stats["total","all",base]
            print("vs",base,*(k+"="+a[k] for k in
                "new_fall strict_new wood protected lost base_first2 first2".split()))
    print("Disjoint evaluation seeds",len(seen))
if __name__=="__main__":check()
