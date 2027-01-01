"""Secondary diagnostics only, without policy or physics execution."""
from .summarize import read
import numpy as np
from collections import Counter

def diagnose():
    pairs,_,_=read("check")
    for kind in ["wood","mat","split"]:
        selected=[p for p in pairs if p[0]["kind"]==kind]
        deltas=[[b["ok"]-a["ok"] for a,b in selected if a["seed"]==i] for i in range(9805000,9805096)]
        means=np.array(deltas).mean(axis=1)
        samples=np.random.default_rng(731).choice(means,(10000,len(means))).mean(axis=1)*100
        print(kind,"k54-q09 pp",round(means.mean()*100,2),"cluster CI",np.round(np.percentile(samples,[2.5,97.5]),2))
        for j in range(2):
            rows=[p[j] for p in selected]
            print(" ",rows[0]["actor"],"refusal reasons",Counter(r["reason"] for r in rows))
            for group in ("back","front","success"):
                v=[r for r in rows if ("success" if r["ok"] else "back" if (r["fall_pitch"] or 0)<0 else "front")==group]
                if not v:continue
                print("  ",group,len(v),"medians at 600ms [baseX comX baseZ pitch leftN rightN]",
                    np.round(np.median([[r[k] for k in ["x600","com600","rise600","pitch600"]]+r["load600"] for r in v],axis=0),2))
            v=[r for r in rows if r['wait']]
            print("   abs pose shift during hold P50/95/max [x mm, pitch deg]",
                  np.round(np.percentile(np.abs([[r["x_wait"],r["pitch_wait"]] for r in v]),[50,95,100],axis=0),3))
            print("   tilt P95/P99/max",np.round(np.percentile([r["tilt"] for r in rows],[95,99,100]),3))
        print(" new falls",Counter(b["seed"] for a,b in selected if a["fall_tick"] is None and b["fall_tick"] is not None))
if __name__=="__main__":diagnose()
