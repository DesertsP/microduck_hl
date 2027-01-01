"""Single-worker diagnostic; read complete rows, never mutating another batch."""
from .retire import *
from . import fused,staged

def examine(name,origin,ref,which):
    base=data(ref)
    q=base["code"]
    if which==["activated"]:
        assert (OUT/ref/"complete.json").exists()
        cases=[c for c,y in next(v for n,v in base.items() if n!="code").items() if y["trigger"]]
    else:
        assert len(which)==4
        cases=[(int(which[0]),*which[1:])]
    inp=json.loads((OUT/origin/"design.json").read_text())
    v=inp["variants"]
    s,_=restore(origin,next(iter(v)))
    run(name,v,cases,s,save=True,runner=record,workers=1,
        initializer=panel_trace.initialize,extra=inp["extra"])
    d=data(name);b=fused.load_fit()
    probe=fused.witness.probe(fused.cue_rebound())
    for c,x in d["code"].items():
        assert q[c]["trajectory"]==x["trajectory"]
        raw=np.load(OUT/name/"traces"/("-".join(map(str,c))+"-code.npy"))
        z=fused.unpack(dict(onsets=fused.identify(probe(raw),b)))
        print(c,[(t,*np.round([p[2],p[6],p[7],x[0],x[1],x[2],np.hypot(x[3],x[4]),x[41],x[40]-x[0]],4).tolist()) if h else None for h in z[1:] for t,p,x in [h or (0,None,None)]])
    for n,r in d.items():
        if n!="code":print(n,*diff(d["code"],r))
if __name__=="__main__":examine(*sys.argv[1:4],sys.argv[4:])
