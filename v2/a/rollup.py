"""Summarise one complete development replay. No unofficial rescoring."""
from .runner import *

def block(a,b):
    z=compare(a,b)
    x={k:a[k] for k in b}
    assert len(b)>0 and set(x)==set(b)
    base=Counter();new=Counter()
    touched=[]
    for k,y in b.items():
        q=x[k]
        base.update(q['hard']);new.update(set(y['hard'])-set(q['hard']))
        if q['trajectory']!=y['trajectory']:touched.append(k)
    def endpoint(d):
        return dict(passed=sum(int(r['success']) for r in d.values()),
            fell=sum(int(r['fall']) for r in d.values()),
            request_max_rad=max(float(r['jump']) for r in d.values()),
            tilt_p95_deg=float(np.percentile([q["tilt"] for q in d.values()],95)),
            slide_p95_mm=float(np.percentile([q["slip_mm"] for q in d.values()],95)),
            mean_proxy=float(np.mean([q["power_proxy"] for q in d.values()])))
    return dict(pairs=len(b),machines=len(set(k[0] for k in b)),
       touched=len(touched),touched_machines=len(set(k[0] for k in touched)),
       changed_without_trigger=sum(not b[k]['trigger'] for k in touched),triggers=z["active"],
       q09=endpoint(x),trial=endpoint(b),saved=z["saved"],new_fall=z["new"],
       new_hard=z["hard"],new_reasons=dict(new),new_pass=z["complete"],
       lost_pass=z["lose"],changed_wood_success=z["wood"])

def rollup(name):
    doc=Path(__file__).parent/"evidence"/(name+"_full.json")
    if doc.exists():return json.loads(doc.read_text())
    spec=json.loads((OUT/name/'design.json').read_text())
    ready=json.loads((OUT/name/'complete.json').read_text())
    assert seal(OUT/name)==ready["hash"]
    d=data(name);a=d["code"];n,=[k for k in d if k!="code"];b=d[n]
    assert set(a)==set(b) and len(a)==len(spec['cases'])
    record=dict(batch=name,variant=n,source=spec["source"],data=ready["hash"],params=spec["variants"][n])
    for bucket,index in (('task',1),('surface',2),('pressure',3),('family',-1)):
        label=lambda k:k[index] if index!=-1 else str(k[0]%4)
        record[bucket]={g:block(a,{k:r for k,r in b.items() if label(k)==g})
                        for g in sorted(set(label(k) for k in b))}
    record["all"]=block(a,b)
    activated={k:r for k,r in b.items() if r['trigger']}
    if activated:record["activated"]=block(a,activated)
    for g,pred in (("standard",lambda k:k[3]=='base' and k[1].startswith(("short","turn"))),
                   ("pressure_short",lambda k:k[3]!='base' and k[1].startswith(("short","turn"))),
                   ("series",lambda k:k[1].startswith(("stick","long","cycle")))):
        part={k:v for k,v in b.items() if pred(k)}
        if not part:continue
        r=record[g]=block(a,part)
        mat={k:v for k,v in part.items() if k[2]=='mat'}
        if mat:r["mat"]=block(a,mat)
    record["new_failures"]=[dict(case=list(k),reasons=sorted(set(y['hard'])-set(a[k]['hard'])),
            loses_pass=a[k]["success"] and not y["success"],errors=y["errors"])
            for k,y in b.items() if (set(y['hard'])-set(a[k]['hard']) or (a[k]['success'] and not y['success']))]
    with doc.open("x") as f:json.dump(record,f,indent=1)
    return record

if __name__=="__main__":
    for name in sys.argv[1:]:
        record=rollup(name)
        print(name,*[record["all"][k] for k in "pairs machines triggers touched touched_machines changed_without_trigger saved new_fall new_hard new_pass lost_pass changed_wood_success".split()])

