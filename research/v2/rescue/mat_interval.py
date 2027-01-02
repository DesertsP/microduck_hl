"""Development-only paired bootstrap on the standard mat, clustered by machine."""
from pathlib import Path
import gzip
import json
import numpy as np
from v2.check import require

HERE=Path(__file__).resolve().parent


def read(folder,name):
    out={}
    with gzip.open(folder/"stats.jsonl.gz","rb") as stream:
        for raw in stream:
            if b'"mat"' not in raw:
                continue
            r=json.loads(raw)
            if r["kind"]!="mat" or r["actor"]!=name:
                continue
            k=r["seed"],r["task"]
            require(k not in out and r["stress"]=="base","duplicate or stress")
            out[k]=(int(r["family"]),int(r["fall"]))
    return out


def panel(n,files,expected):
    cols=[read(HERE.parent/"evidence"/f if f.startswith("F") else HERE/f,a)
          for a,f in zip(("code","G37","P37"),files,strict=True)]
    keys=sorted(cols[0])
    ids=sorted(set(k[0] for k in keys))
    require(len(ids)==n and len(keys)==n*5 and all(sorted(c)==keys for c in cols),"grid")
    require(len(set(k[1] for k in keys))==5,"commands")
    pairs=np.array([[c[k] for c in cols] for k in keys]).reshape(n,5,3,2)
    families=pairs[:,0,0,0]
    require((pairs[:,:,:,0]==families[:,None,None]).all(),"family mismatch")
    falls=pairs[:,:,:,1].sum(axis=1)
    require(list(falls.sum(axis=0))==expected,"counts")
    rng=np.random.default_rng(20270101+n)
    accum=np.zeros((10000,3),dtype=np.int64)
    for family in np.unique(families):
        subset=falls[families==family]
        # Draw each machine once per sampled index, keeping its five commands together.
        accum+=subset[rng.integers(len(subset),size=(len(accum),len(subset)))].sum(axis=1)
    require((accum[:,0]>0).all(),"zero sampled denominator")
    for j,name in enumerate(("G37","P37"),1):
        pct=100*(1-accum[:,j]/accum[:,0])
        low,high=np.quantile(pct,[.025,.975])
        print(f"{n} {name}: {100*(1-expected[j]/expected[0]):.1f}% [{low:.1f}, {high:.1f}]")


if __name__=="__main__":
    panel(128,["F09","F09","F25"],[52,23,35])
    panel(256,["F15","F15","confirm37"],[108,57,76])
