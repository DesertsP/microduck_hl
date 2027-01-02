import json,gzip
from v2.regress.harness import *
def data(batch):
    path=Path("v2/regress/evidence")/batch
    cases=json.loads((path/"design.json").read_bytes())["cases"]
    with gzip.open(path/"stats.jsonl.gz") as f:
        for c in cases:
            a=json.loads(next(f));next(f)
            yield tuple(c),a
if __name__=="__main__":
    h=Harness(q09_monitor(),[0]*12)
    for batch in ["pre63_regress","broad64_regress","shadow_full02"]:
        samples=[]
        for c,a in data(batch):
            if c[0]!='rise':continue
            b,y=h.run(c,'code')
            assert a['trajectory']==b['trajectory']
            start=b['rise_start']
            z=y[start:start+65]
            trend=np.arctan2(z[:,19],-z[:,21])+.08*z[:,17]
            samples.append((c,b,trend))
        ok=np.array([t for _,a,t in samples if a['success']])
        for c,a,t in samples:
            if a['fall']:print(c[1:],a['rejected'],round(a['fall_pitch']),np.round(t[15:60:4],2))
        print('minmax',np.round(ok.min(0)[15:60:4],2),np.round(ok.max(0)[15:60:4],2),flush=True)
