"""Attribute an intervention to an observed cue, not to a physical cause.
A63, A66 only. No simulator calls or data outside the active development set.
"""
from . import fused,staged
from .runner import *

def profile(name):
    verify=fused.eligible if name=="a63" else staged.onset
    assert name in ("a63","a66")
    root=OUT/name;design=json.loads((root/"design.json").read_text())
    ready=json.loads((root/"complete.json").read_text())
    assert seal(root)==ready["hash"]
    source=design["extra"]
    obs=fused.claims(tuple(source["groups"]),np.array(source["beta"]),fused.variants())
    d=data(name);a=d["code"];assert set(a)==set(obs)
    results=dict(batch=name,hash=ready["hash"],eligibility="prospective sensor estimate checked against each actual first activation",n=len(a))
    assert all(v["trajectory"]==obs[k][0]["trajectory"] for k,v in a.items())
    for n,k in design["variants"].items():
        if n=="code":continue
        out={};b=d[n]
        kinds=defaultdict(dict)
        for key,y in b.items():
            z=obs[key]
            t=verify(z,k)
            assert t==y["first_trigger"]
            if t<0:
                assert y["trajectory"]==a[key]["trajectory"]
                continue
            cue=tuple(g for g,h in enumerate(z[1:]) if h and h[0]==t and
                      verify([z[0],z[1] if g==0 else None,z[2] if g==1 else None],k)==t)
            assert cue
            label=["direct","crest"][cue[0]] if len(cue)==1 else "both"
            kinds[label][key]=y
        for label,r in kinds.items():
            t=[y["first_trigger"] for y in r.values()]
            lead=[a[c]["first10"]-v["first_trigger"] for c,v in r.items() if a[c]["fall"] and a[c]["first10"] is not None]
            saved_no_pass=Counter(e for c,v in r.items() if a[c]["fall"] and not v["fall"] and not v["success"] for e in v["errors"])
            out[label]=dict(summary=compare(a,r),
                lead_frames_to_original_10deg_on_falls_min_med_max=[float(q) for q in np.percentile(lead,[0,50,100])] if lead else [],
                machine_count=len(set(c[0] for c in r)),
                comparable_stops=sum(a[c]["stop_mm"] is not None and v["stop_mm"] is not None for c,v in r.items()),
                crossed_stops=sum(a[c]["stop_mm"]<=50.<v["stop_mm"] for c,v in r.items()
                    if a[c]["stop_mm"] is not None and v["stop_mm"] is not None),
                remaining_reasons_on_saved=dict(saved_no_pass),
                new_hard=[list(c) for c,v in r.items() if set(v["hard"])-set(a[c]["hard"])])
        results[n]=out
    path=Path(__file__).parent/"evidence"/(name+"_cues.json")
    if path.exists():assert json.loads(path.read_text())==results
    else:
        with path.open("x") as f:json.dump(results,f,indent=1)
    return results
if __name__=="__main__":
    for name in sys.argv[1:]:
        r=profile(name)
        for n,v in r.items():
            if n[0] in 'cd' and n[1:].isnumeric():
                print(name,n,*[(lab,s["summary"].get("active",0),s["summary"].get("saved",0),s["summary"].get("complete",0)) for lab,s in v.items()])

