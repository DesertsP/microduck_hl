"""Development diagnosis only. Compare q09, earlier and later interventions.
No simulator phase label, seed, or future outcome is exposed to a candidate.
This script explicitly overrides first-intervention time in diagnostic probes.
"""
from .balanced import *
from . import runner
from .records import all_records,signals

def groups():
    r,o=all_records("train")
    old=data("a13")["b05"]
    # Match by causal, recent tilt, gyro and both legs. The group labels
    # use outcomes, but the distance never reads observations after the pivot.
    indices=[0,1,2,3,4,8,9,10,17,18,19,22,23,24,31,32,33]
    x=o[:,:,indices]
    scale=np.array([.9,.6,1.6,.048,.06]+[.24]*6+[3.5]*6)
    selected={}
    for task in ("short30","short20","short14"):
        idx=np.array([i for i,z in enumerate(r) if z["task"]==task])
        # Widely separated stable and visibly unsettled non-fall groups.
        pool=[np.array([i for i in idx if r[i]["success"] and r[i]['tilt']<7]),
              np.array([i for i in idx if not r[i]['fall'] and not r[i]['hard'] and r[i]['tilt']>=8.5])]
        for i in idx:
            z=r[i];k=key(z)
            if z['kind']!='mat' or not z["fall"] or k not in old:continue
            t=old[k]["first_trigger"]
            if t<80 or t>=238:continue
            group=[(i,t)]
            for p in pool:
                keep=np.array([ix for ix in p if key(r[ix]) not in selected and r[ix]['seed']!=z['seed']])
                if not keep.size:break
                candidates=np.arange(max(t-18,72),min(238,t+19))
                cost=np.zeros((len(keep),len(candidates)))
                for j in (0,3,7):
                    a=x[keep[:,None],candidates[None,:]-j,:]
                    d=(a-x[i,t-j,:])/scale
                    cost+=np.mean(d*d,axis=2)
                u,v=np.unravel_index(np.argmin(cost),cost.shape)
                group.append((int(keep[u]),int(candidates[v])))
            if len(group)!=3:continue
            for label,(ix,at) in zip(("fall","stable","unsettled"),group):
                selected[key(r[ix])]=dict(row=int(ix),pivot=int(at),group=int(i),type=label)
    return selected

def prepare(source,save,extra):
    init(source,save,extra)
    global cases,refs
    cases={tuple(row['case']):row for row in extra['pivots']}
    refs=rows()

def simulate(item):
    n,k,c=item
    meta=cases[c];o=refs[meta["row"]]
    base=k is None
    cutoff=o['ticks'] if base else meta["pivot"]+int(k[7])
    settings=None if base else list(k)
    if settings:settings[7]=cutoff
    row,y,aux=runner.bench.run(*c,"code" if base else "adaptive",settings,trace=True)
    raw=load(o)
    assert np.array_equal(y[:cutoff],raw[:cutoff])
    assert base or row["first_trigger"]==cutoff
    row.update(actor=n,origin=meta["row"],paired=meta['group'],category=meta['type'],prefix_sha=sha(y[:cutoff].tobytes()))
    return row

def force_source(blob):
    s=source(blob,"guard.c")
    return s.replace("if(danger)a[28]=k[6]+1.;","if(a[19]==k[7]+1.)a[28]=k[6]+1.;")

if __name__=="__main__":
    name=sys.argv[1]
    blob=pack(OUT/"a10"/"balance1.npz")
    pivots=groups();extra={"pivots":[dict(case=k,**m) for k,m in pivots.items()],"data_sha":sha(blob)}
    v={"code":None}
    for offset in (-8,-4,0,4,8):
        v["at"+str(offset)]=[.095,.025,1.,.14,.14,.18,400,offset,.24,.72,1.,1.]
    run(name,v,list(pivots),force_source(blob),runner=simulate,initializer=prepare,extra=extra)
    summarize(name)

