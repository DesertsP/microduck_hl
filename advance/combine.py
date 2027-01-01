"""Curriculum with mirrored and held-out-in-development challenges."""
from .shield import *
from . import search
import copy
def merge():
    folder=STORE/'mixed'
    if folder.exists():return
    folder.mkdir()
    with gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=2) as f:
        for tag in ('wide','mirrored','dev'):
            for c,r in suite.read(tag):
                f.write((dump([c,{k:r[k] for k in ('full_base','full_execution')}])+'\n').encode())
    (folder/'end.json').write_text(dump(dict(sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
def base_list():
    a=get('move2',40)
    b=get('joint1',40)
    out=[]
    for cfg in [a,b,get('joint1',54)]:
        out.extend([make(cfg,-.018,.052,.96,.74,.19,1.55,.17,.06,.028),
                    make(cfg,-.005,.05,.96,.45,.30,1.35,.18,.05,.04)])
    out.extend([get('tracking',14),get('tracking',23)])
    return out
def combos():
    out=[]
    for j,cfg in enumerate(base_list()):
        out.extend([cfg,variant(cfg,.31,.092,.0,.0)])
    return out
def challenge(rng,dev,stage,size):
    groups=[[0.],[.14,.24,.34],[.44,.54],[.68,.84],[1.,1.2]]
    ratios=[[.15,.27,.25,.18,.15],[.13,.21,.21,.23,.22],[.1,.17,.21,.25,.27]][stage]
    counts=np.diff(np.r_[0,np.round(size*np.cumsum(ratios)).astype(int)])
    out=[]
    for group,count in zip(groups,counts):
        opts=[i for i,(c,b) in enumerate(dev) if c[-1] in group]
        out.extend(rng.choice(opts,size=count,replace=False).tolist())
    return out
def utility(rows,data):
    a=np.array([(c[-1],r['fall']-float(b['full_execution']['fall']),r['success'],r['dense'],bool(r['hard']),
                 min(1.,max(0.,r['gain']/.5))*min(1.,r['sw']/6.),r['fall']) for (c,b),r in zip(rows,data)])
    clean=a[:,0]==0
    val=0.
    for g in ((0.,.14,.24,.34),(.44,.54),(.68,.84),(1.,1.2)):
        z=a[np.isin(a[:,0],g)]
        if not len(z):continue
        mean=z[:,1].mean()
        val+=(mean+.55*max(mean,0))*(.43 if g[0]==0 else .25)
    val+=.35*a[clean,6].mean()-.07*a[clean,5].mean()-.045*a[clean,2].mean()
    val+=-.05*a[:,2].mean()+.015*a[:,4].mean()-.045*a[:,3].mean()
    return float(val)
def search_space():
    ranges=contract(DEFAULT|WALK,.45)|contract(TUNE,.50)|contract(C_EXTRA,.48)
    ranges[57]=(.12,.0,.75)
    ranges[58]=(.016,.04,.17)
    ranges[59]=(.09,-.5,.5)
    ranges[60]=(.10,-.48,.48)
    return ranges
def improve(tag,cfg,n=60,size=160,workers=5,seed=173):
    activate_guard()
    merge()
    search.energy=utility
    search.generate=challenge
    evolve(tag,cfg,search_space(),n,size,14,workers,seed,'mixed')
    race(tag+'eval',[get(tag,i) for i in [n//5,n//3,n//2,2*n//3,4*n//5,n-1]],[0.]+LEVELS,workers)
def rank(name):
    folder=STORE/name
    trial=json.loads((folder/'trials.json').read_text())
    dev={tuple(c):r for c,r in suite.read(trial['bench'])}
    cases=trial['cases']
    out=[]
    for i,cfg in enumerate(trial['configs']):
        if not (folder/f'{i}.gz').is_file():break
        data=list(map(json.loads,gzip.open(folder/f'{i}.gz')))
        gaps=np.array([sum(r['fall']-int(dev[tuple(c)]['full_execution']['fall']) for c,r in zip(cases,data) if c[-1]==l) for l in LEVELS])
        ok=sum(r['success'] for r in data)
        clean=sum(r['fall'] for c,r in zip(cases,data) if not c[-1])
        key=(int(max(0,gaps.max())),int(gaps.clip(0).sum()),clean,-ok,int(gaps.sum()))
        out.append((key,i,gaps.tolist()))
    return sorted(out)
if __name__=='__main__':
    activate_guard()
    race('combined',combos(),[0.]+LEVELS,4)
    print('ranking',rank('combined'),flush=True)

