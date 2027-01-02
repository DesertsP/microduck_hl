"""Matched development-only review. Show active-on-success and failures apart
from gross gains. Confidence bands resample whole machine IDs within panels.
A screened non-trigger inherits q09. A 'full' cohort cannot inherit a row.
"""
from collections import defaultdict,Counter
from .screen import HERE,key,digest,changes
from .summary import rows_of
from v2 import check
from .archive import create
import json,sys,struct,numpy as np

def stat(rows):
    def val(r,f): return np.array([x[f] for x in r if x.get(f) is not None],float)
    def pxx(x):
        return [] if len(x)==0 else [round(x0,5) for x0 in np.percentile(x,[50,95,100])]
    b,c=zip(*rows)
    acc=Counter()
    hard=Counter()
    for a,z in rows:
        for r in [a,z]:
            if r['fall'] and not r['hard']:raise RuntimeError(key(r))
        diff=check.pair(a,z)
        acc.update(diff)
        if diff['new_hard']:hard.update(check.flags(z)-check.flags(a))
    return dict(totals=acc,new_reasons=hard,
       p50_95_max={f:[pxx(val(b,f)),pxx(val(c,f))] for f in ('slip_mm','stop_mm','tilt','vx_err','vy_err','turn_err','power_proxy')})
def interval(groups):
    rng=np.random.default_rng(3107)
    tot=np.zeros((5000,2))
    for label,rows in groups.items():
        machines=defaultdict(lambda:np.zeros(2))
        for a,b in rows:
            if a['kind']=='mat':machines[a['seed']]+=[int(a['fall']),int(b['fall'])]
        if not machines:continue
        v=np.array([machines[s] for s in sorted(machines)])
        for j in range(0,len(tot),100):
            draw=rng.integers(0,len(v),size=(100,len(v)))
            tot[j:j+100]+=v[draw].sum(1)
    w=tot[:,0]>0
    if not np.any(w):return []
    return list(np.percentile((1-tot[w,1]/tot[w,0])*100,[2.5,50,97.5]).round(3))
def table(dest,actor,labels):
    fingerprint=None; meta={}; samples={}; seen=set();exception=[]
    for label in labels:
        d,src,computed=rows_of(label)
        cid=(d['source'],digest(struct.pack('<12d',*d['variants'][actor])))
        if fingerprint is None:fingerprint=cid
        if cid!=fingerprint:raise ValueError('heterogeneous controllers')
        rows={key(r):r for r in computed if r['actor']==actor}
        if seen&set(src) or not set(rows)<=set(src):raise ValueError('nonpaired or duplicate')
        if d.get('full') and set(src)!=set(rows):raise ValueError('incomplete')
        seen.update(src)
        pairs=[(src[k],rows.get(k,src[k])) for k in sorted(src)]
        samples[label]=pairs
        meta[label]=dict(n=len(src),simulated=len(rows),screened_only=len(src)-len(rows),
                         conditions=d['baseline'],full=d.get('full',False),baseline_sha256=d['baseline_hash'])
    allrows=[x for g in samples.values() for x in g]
    for a,b in allrows:
        diff=check.pair(a,b)
        if any(diff[f] for f in ['new_fall','new_hard','new_jump','protected','lost']):
            exception.append(dict(case=key(a),original=a['trajectory'],candidate=b['trajectory'],new_flags=sorted(check.flags(b)-check.flags(a)),
                                  base_errors=a['errors'],candidate_errors=b['errors'],lost=diff['lost'],trigger=b['first_trigger']))
    groups={}
    for f in ('kind','family','task','stress'):
        groups[f]={str(name):stat([x for x in allrows if x[0][f]==name]) for name in sorted({a[f] for a,b in allrows})}
    delta={}
    for label,pairs in samples.items():
        delta[label]={kind:sum(int(b['success'])-int(a['success']) for a,b in pairs if a['kind']==kind) for kind in sorted({a['kind'] for a,b in pairs})}
    out=dict(development=True,actor=actor,source=fingerprint[0],knobs_hash=fingerprint[1],cohorts=meta,
             overall=stat(allrows),groups=groups,mat_fall_delta_boot_percent=interval(samples),net_pass_by_surface=delta,exceptions=exception)
    create(HERE/'evidence'/f"{dest}.json",(json.dumps(out,indent=1,allow_nan=False)+'\n').encode())
    print(dest,'flag,preserved hash,fall,removed,net,mat fall pair,mat removed/full,CI,declines')
    t=out['overall']['totals'];m=groups['kind']['mat']['totals']
    print(t['new_hard'],t['protected'],t['new_fall'],t['rescued'],t['passed']-t['base_pass'],
          m['base_fall'],m['fall'],m['rescued'],m['full_rescue'],out['mat_fall_delta_boot_percent'],
          [(l,k,v) for l,q in delta.items() for k,v in q.items() if v<0])
if __name__=='__main__':table(sys.argv[1],sys.argv[2],sys.argv[3:])
