"""Detailed, signed-by-hash per-episode records, identical scoring for all actors."""
from .delivery import *
from .reward import augment
from .motion import recovery_time
import platform
def init_world(src,actors,modes):
    global lab
    lab=Lab('execution' in actors,'full' in modes,'walk' in modes,src)
def measure(c,d):
    y,z,_,s,x,seg,off=d
    r=score(c,d)
    augment(c,d,r)
    valid=len(y) if z is not None or r['refuse']<0 else max(len(y)-1,0)
    m=y[:valid]
    act=m[:,64:78];delta=abs(act-m[:,78:92])
    clipped=delta>1.e-7
    before=min([n for n in (r['at'],r.get('at5',-1)//4,r['refuse'],len(m)) if n>=0])
    active=clipped[:before]
    r['span']=before
    r['sat']=int(active.any(1).sum())
    r['sat_axes']=active.sum(0).tolist()
    r['sat_early']=int(active[:c[3]].any(1).sum())
    r['sat_max']=round(float(delta[:before].max(initial=0.)),6)
    t=np.arange(1,before+1)[:,None]
    r['sat_run']=int((t-np.maximum.accumulate(np.where(active,0,t),axis=0)).max(initial=0))
    if z is not None:
        recovery_time(c,d,r)
        r.update(raw_over=int(s[3270]),raw_max=round(float(s[3271]),6),shaping=round(float(s[3272]),6))
        zz=z.reshape(-1,16)
        r['impact100']=[round(float(zz[r['impact']:r['impact']+20,i].sum()*.005),6) if r['impact']>=0 else 0. for i in range(4)]
        r['load_head']=float(r['peaks'][0])
        r['neck_first']=first(zz[:,1]>.2)
    return r
def evaluate(job):
    c,actors,modes=job
    return c,{mode+'_'+a:measure(c,lab.simulate(c,a,mode)) for mode in modes for a in actors}
def detail(folder,cases,actors,src,modes=('full',),workers=7):
    folder.mkdir(exist_ok=False,parents=True)
    meta=metadata(src)
    assert meta['execution']==HASH
    meta.update(actors=actors,modes=modes,cases=cases,scoring=sha((DIR/'evaluate.py').read_bytes()),
                reward=sha((DIR/'reward.py').read_bytes()))
    (folder/'design.json').write_text(dump(meta))
    lab0=Lab('execution' in actors,'full' in modes,'walk' in modes,src)
    st=time.time()
    with ProcessPoolExecutor(workers,initializer=init_world,initargs=(src,actors,modes)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=3) as f:
        for i,data in enumerate(pool.map(evaluate,((case,actors,modes) for case in cases),chunksize=4),1):
            f.write((dump(data)+'\n').encode())
            if i%1500==0:print(folder.name,i,len(cases),round(time.time()-st),flush=True)
    end=dict(cases=i,episodes=i*len(actors)*len(modes),seconds=round(time.time()-st,2),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))
    (folder/'end.json').write_text(dump(end));print(folder.name,end,flush=True)
def load(folder):
    meta=json.loads((folder/'end.json').read_text())
    assert sha((folder/'pairs.jsonl.gz').read_bytes())==meta['sha256']
    with gzip.open(folder/'pairs.jsonl.gz') as f:
        return list(map(json.loads,f))
def verify_trials(base,name,configs,workers=5):
    cases=grid(base,1296,LEVELS)
    assert 91000000<=base<91900000
    folder=STORE/name
    folder.mkdir(exist_ok=True)
    if not (folder/'control/end.json').is_file():
        detail(folder/'control',cases,['base','execution'],restore(),workers=workers)
    for tag,cfg in configs:
        if (folder/tag/'end.json').is_file():continue
        src=build(cfg)
        print(tag,checks(src),flush=True)
        detail(folder/tag,cases,['test'],src,workers=workers)
        (folder/tag/'config.json').write_text(dump(cfg))
def audit():
    return [('b10',get('move2',10)),('b40',get('move2',40)),('a31',get('adapt1',31)),('b51',get('move2',51)),('c0',joint()),('b20',get('move2',20))]
if __name__=='__main__':verify_trials(91060000,'audit',audit(),5)
