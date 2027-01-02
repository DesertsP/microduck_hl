"""Offline integrity and matched-outcome audit. No device or telemetry needed."""
from pathlib import Path
from collections import Counter
import json,gzip,hashlib
root=Path(__file__).resolve().parent
def read(name):
    path=root/name
    p=json.loads((path/"plan.json").read_bytes())
    raw=gzip.decompress((path/"stats.gz").read_bytes())
    rows=[json.loads(r) for r in raw.splitlines()]
    done=json.loads((path/"done.json").read_bytes())
    assert hashlib.sha256(raw).hexdigest()==done["sha"]
    assert [k for k,g in rows]==p["keys"]
    assert all(set(g)==set(p["params"]) for k,g in rows)
    assert sum(len(g) for k,g in rows)==done["episodes"]
    print(name,done["episodes"])
    return p,rows
def report(rows):
    c=Counter()
    for k,g in rows:
        a,b=g["stock"],g["candidate"]
        assert a["start_hash"]==b["start_hash"]
        if not b["active"]:assert a["trajectory"]==b["trajectory"]
        def hard(x):return set(x["hard"]+x["audit_hard"])
        c.update(n=1,on=b["active"]>0,saved=a["fall"] and not b["fall"],full=a["fall"] and b["success"],
            new=b["fall"] and not a["fall"],lost=a["success"] and not b["success"],
            extra=bool(hard(b)-hard(a)),changed=a["success"] and a["trajectory"]!=b["trajectory"])
        for prefix,r in zip("AB",(a,b)):
            for label,value in dict(ok=r["success"],fall=r["fall"],back=r["fall"] and r["fall_pitch"]<0,
                before=(r["fall_tick"] or 0)<0,ref=r["refused"],limit="limit" in r["hard"],audit=bool(r["audit_hard"]),
                resume=r["resumed"],stable=r["success"] and r["resumed"] and not hard(r)).items():
                c[prefix+label]+=value
    return dict(c)
if __name__=="__main__":
    dev=set()
    for name in ("screen","pulse","tune","cross","windows"):
        dev.update(k[0] for k,g in read(name)[1])
    freeze=json.loads((root/"freeze.json").read_bytes())
    for name in ("hold","board"):
        p,rows=read(name)
        assert p["params"]["candidate"]==freeze["params"]
        assert hashlib.sha256((root/name/"assist.c").read_text().encode()).hexdigest()==freeze["sha"]
        assert not dev.intersection(k[0] for k,g in rows)
        if name=="hold":keys=p["keys"]
        else:assert keys==p["keys"]
        print(report(rows))
        for col in (4,5):
            for label in sorted({k[col] for k,g in rows}):
                r=report([(k,g) for k,g in rows if k[col]==label])
                print(label,*[r[x] for x in "n Aok Bok Afall Bfall saved new extra lost changed on".split()])
        for k,g in rows:
            if g["stock"]["fall"]!=g["candidate"]["fall"]:
                print(k,g["candidate"]["on"],*[x["fall_tick"] for x in g.values()])
