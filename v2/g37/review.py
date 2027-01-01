"""Read-only, fail-closed paired review, with optional exclusive creation of tables."""
import csv,io,sys
from collections import defaultdict
from .unify import *
from .run import check
from . import run

def csvdata(rows):
    f=io.StringIO(newline="")
    cols=list(dict.fromkeys(k for row in rows for k in row))
    if cols:
        w=csv.DictWriter(f,cols,lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    return f.getvalue().encode()

def reverse_rows(path,cases):
    d=json.loads((path/"design.json").read_bytes())
    e=json.loads((path/"complete.json").read_bytes())
    require(e["design_sha256"]==digest((path/"design.json").read_bytes()),"design")
    require(list(map(tuple,d["cases"]))==cases,"schedule")
    totals=Counter()
    h=hashlib.sha256()
    with gzip.open(path/"stats.jsonl.gz","rb") as f:
        for key in cases:
            g={}
            for n in NAMES:
                line=f.readline()
                h.update(line)
                a=json.loads(line,object_pairs_hook=check.gate.unique)
                require(a["actor"]==n,"order")
                a["actor"]="code" if n=="code" else "candidate"
                audit.check_row(key,a["actor"],a)
                a["actor"]=n
                totals.update({n+"/n":1,n+"/pass":int(a["success"]),n+"/fall":int(a["fall"])})
                g[n]=a
            yield key,g
        require(not f.read(1) and h.hexdigest()==e["sha256"] and dict(totals)==e["totals"],"reverse data")

def rows(path,labels,combined):
    lock=json.loads((path/"lock.json").read_bytes())
    if combined:
        lock.pop("parent")
        require(manifest(lock["start"])==lock and compose()[0].encode()==(path/"merged.c").read_bytes(),"merged")
    else:
        require(lock["inputs"]==run.identity(["joint","G37","P37"]) and
                lock["driver"]==digest(Path(run.__file__).read_bytes()) and
                lock["protocol"]==digest((path/"PROTOCOL.md").read_bytes()) and
                digest((path/"source.c").read_bytes())==lock["inputs"]["joint"][0],"freeze")
    ids=set()
    for label in labels:
        folder=path/label
        expected=grid(label,lock["start"]) if combined else run.grid(label)[0]
        require(len(set(expected))==len(expected),"cases")
        if label=="back":
            seeds={k[1] for k in expected}
            entries=reverse_rows(folder,expected)
        else:
            seeds={k[0] for k in expected}
            d,g,e=check.read(folder)
            require(list(g)==expected,"plan")
            if not combined:
                require(d["inputs"]==lock["inputs"] and digest(t.encode(expected))==lock["plan"][label]
                        and d["driver"]==lock["driver"],"input identity")
                if label=="holdmain":
                    require(d["model"]=="1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f","velstand")
            names=set(NAMES) if combined else {"code","joint","G37","P37"}
            if label=="holdmain":names.update(["export","execution"])
            require(set(d["variants"])==names,"actors")
            entries=g.items()
        require(not seeds.intersection(ids),"shared seeds")
        ids.update(seeds)
        for key,g in entries:
            tag=label
            if label=="back":
                tag="switch" if isinstance(key[2],str) and "_" in key[2] else key[0]
            yield tag,key,g,label=="back"

def score(allrows,combined):
    counts=defaultdict(Counter)
    exceptions=[]
    for panel,key,g,extra in allrows:
        target="merged" if combined else "joint"
        pairs=[("code",n) for n in g if n!="code"]+[(n,target) for n in ([NAMES[1]] if combined else ["G37","P37"])]
        for parent,name in pairs:
            a,b=g[parent],g[name]
            delta=check.pair(a,b)
            fresh=check.flags(b)-check.flags(a)
            if extra:
                _,flags=audit.pair_summary((a,b))
                fresh.update(set(flags)-{"wood_changed"})
            if delta["new_jump"]:fresh.add("jump")
            if combined and parent==NAMES[1] and (not extra or panel=="rise"):
                require(not delta["changed"],"unrelated path changed "+str(key))
            elif combined and parent==NAMES[1] and not b.get("reverse_ticks",0):
                require(not delta["changed"],"uncommanded change "+str(key))
            protected=a["kind"]=="wood" and a["success"]
            delta.update(wood=int(protected),wood_fall=int(a["kind"]=="wood" and b["fall"]),
                strict_new=int(bool(fresh)),non_slide_new=int(bool(fresh-{"slide"})),
                rr_active=int(b.get("reverse_ticks",0)>0),
                base_first2=int(a.get("fall_first2",False)),first2=int(b.get("fall_first2",False)))
            for group in ("all","ground/"+a["kind"],"task/"+str(a["task"]),"family/"+str(a["family"])):
                for suite in (panel,"total"):
                    counts[(suite,group,parent,name)].update(delta)
            if name==target and (fresh or delta["protected"] or delta["lost"]):
                exceptions.append(dict(panel=panel,key=str(key),parent=parent,name=name,
                    new="|".join(sorted(fresh)),lost=delta["lost"],wood=delta["protected"],
                    fall0=a["fall"],fall1=b["fall"],slip0=a["slip_mm"],slip1=b["slip_mm"],
                    error="|".join(b["errors"])))
    result=[dict(panel=l,group=g,parent=a,actor=b,**s) for (l,g,a,b),s in counts.items()]
    for r in result:
        if r["group"]=="all" and (r["panel"]=="total" or r["actor"]==target):
            print(*(r[k] for k in "panel parent actor n base_fall fall rescued new_fall strict_new protected base_pass passed lost".split()))
    return result,exceptions

def main(which,write):
    combined=which=="unified"
    labels=PANELS if combined else ("holdmain","holdstress","holddrive","holdmat")
    path=FOLDER if combined else HERE
    require(all((path/l/"complete.json").is_file() for l in labels),"wait until all complete")
    table,events=score(rows(path,labels,combined),combined)
    for name,data in (("comparison",table),("risks",events)):
        dest=path/(name+".csv")
        raw=csvdata(data)
        if write:
            with dest.open("xb") as f:f.write(raw)
        else:require(dest.read_bytes()==raw,"changed "+name)

if __name__=="__main__":main(sys.argv[1],"--write" in sys.argv)
