"""Recompute A71 first eligible timestamps using only q09 histories."""
from . import timing,swingbank
from .coupled import *
import json

def guard(p,x,pk,b,k):
    first=qualify(p,x,pk,b,variants()["p00"])
    hits=np.flatnonzero(first)
    result=np.zeros(len(p),dtype=bool)
    if not len(hits):return result
    j=hits[0];r=x[j]
    reverse,crest=b[:,:200]@r+b[:,200]
    result[j]=(reverse>k[0] and crest>k[1] and p[j,6]<k[2] and
        r[1]>-k[4] and r[2]<k[5] and np.hypot(r[3],r[4])<k[8] and
        r[7]>k[6] and r[47]>k[7] and r[0]<k[10] and r[8]>k[11])
    return result

def check(name,ref,version="timing"):
    assert version=="timing"
    d=data(name);a=d["code"]
    v=timing.fixed_variants()
    src=json.loads((OUT/name/'design.json').read_text())
    assert {n:k for n,k in src['variants'].items() if n!='code'}==v
    b=np.array([float("%.11g"%w) for w in fused.load_fit().ravel()]).reshape(2,-1)
    before=Counter();all_cases=0
    total=Counter();found=set()
    for row in read(ref):
        all_cases+=1
        if row["fall"]:before[row["kind"]]+=1
        c=key(row)
        hit=swingbank.shortlist(row,b,v,guard)
        if c not in a:
            assert all(i<0 for i in hit.values()),c
            continue
        found.add(c)
        assert row['trajectory']==a[c]['trajectory'],c
        for n,t in hit.items():
            y=d[n][c]
            assert y['first_trigger']==t,(n,c,t,y['first_trigger'])
            if t<0:assert y['trajectory']==row['trajectory'],(n,c)
            else:total[n]+=1
    assert set(a)==found
    print(name,ref,all_cases,dict(before),'checked pairs',len(a),dict(total))
    state=dict(batch=name,reference=ref,q09_cases=all_cases,q09_falls_by_surface=dict(before),
        physical_pairs_per_candidate=len(a),activity_counts=dict(total),
        coverage="checked q09 baseline and first trigger on physical pairs, screening elsewhere",
        q09_sha=json.loads((OUT/ref/"complete.json").read_text())["hash"],
        replay_sha=json.loads((OUT/name/"complete.json").read_text())["hash"])
    path=Path(__file__).parent/"evidence"/(name+"_screen.json")
    if path.exists():assert json.loads(path.read_text())==state
    else:
        with path.open("x") as f:json.dump(state,f,indent=1)

if __name__=="__main__":
    name,ref=sys.argv[1:3]
    if len(sys.argv)>3:
        if sys.argv[3]=="strict":
            swingbank.replay(name,[ref],timing.fixed_variants,timing.source_c,guard)
        else:timing.screen(name,[sys.argv[3]])
    check(name,ref)

