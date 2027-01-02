"""Replay the isolated A47 and B30 corrective histories on the merged package."""
from . import trial as t,check,straight_stop
import json,time
from .b import b30

def main(dest):
    src=straight_stop.with_brake(b30.source())
    t.initialize(src,b30.variants(),None,False)
    items=[]
    start=time.time()
    for batch,actor in (('a/a47','v05'),('b/n30','t0.69_0.44')):
        run=t.OUT/batch
        for r in map(json.loads,(run/'stats.jsonl').open('rb')):
            if r['actor']!=actor or not r['trigger'] or r['stress']!='base':continue
            k=tuple(r[j] for j in check.KEY)
            if not (9610000<=k[0]<9670000):raise ValueError('not development')
            if k[1] not in t.TASKS or k[2] not in t.KINDS:continue
            y=t.work(k)[0]
            items.append(dict(source=batch,actor=actor,case=k,prior=r['trajectory'],merged=y['trajectory'],
                       prior_at=r['first_trigger'],merged_at=y['first_trigger']))
    same=sum(z['prior']==z['merged'] and z['prior_at']==z['merged_at'] for z in items)
    t.put(dest,dict(controller=t.sha(src.encode()),same=same,n=len(items),elapsed=time.time()-start,cases=items))
    print(len(items),same)
if __name__=='__main__':
    import sys
    main(t.Path(sys.argv[1]))
