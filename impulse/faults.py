"""Fail-safe tests from genuinely reached physical service states."""
from .recovery import *
def inject(c,k,when,label):
    def stimulus(x,b,d,z):
        packet(c,k,'ok')(x,b,d,z)
        if label=='deny':x[when:,3]=HEALTH+CLEAR
        elif label=='space':x[when:,3]=HEALTH+ENABLE
        elif label=='bus':x[when:,3]=126
        elif label in ['stop','cancel','takeover']:
            x[when:,4]+={'stop':STOP,'cancel':CANCEL,'takeover':TAKEOVER}[label]
        elif label=='identity':x[when:,5]=55
        elif label=='duplicate':x[when:,6]=when
        else:x[when:,4]-={'stale':FRESH,'path':PATH,'pose':POSE,'route':PLAN,'valid':VALID}[label]
    return stimulus
def setup(src):
    global scene
    scene=Sequence(src)
def fault(job):
    c,k,stage,when,label=job
    y,z,log,s,x,seg,off=scene.simulate(c,'test',length=1075,extra=inject(c,k,when,label))
    phase=log[:,0];mode=log[:,1];after=mode[when:]
    refused=y[:,15].astype(int)&16
    earlier=first(phase==2);walk=first(mode==3)
    no_motion=not np.any(after==3)
    no_write=bool(np.all(refused[when:]>0))
    locked=bool(np.all(after==5))
    entered=bool((mode[when-1]=={'await':1,'rise':1,'ready':2,'moving':3}[stage]))
    if stage=='await':ok=no_motion and earlier<0 and no_write
    elif stage=='rise':ok=no_motion and locked and no_write
    elif label in ('bus','takeover') or (stage=='ready' and label in ('deny','space')):
        ok=no_motion and locked and no_write
    elif stage=='ready':ok=no_motion and walk<0 and not locked
    else:ok=no_motion and mode[when]==4 and log[when,3]==log[when-1,3]
    return [job,dict(entered=entered,passed=bool(entered and ok),walk=walk,up=first(phase==6),begin=earlier,
                  locked=locked,reason=int(s[9]),no_write=no_write,no_motion=no_motion,
                  fall_after=bool(np.any(z[when:,:,10]<2**-.5)),hash=sha(y.tobytes()))]
def jobs(rows,count=4):
    out=[]
    for k in [1,2]:
        complete=[(c,r['test']) for c,kind,f,r in rows if kind==k and r['test']['elapsed']>=60 and r['test']['halt']>=0 and r['test']['relapse']<0]
        for c,r in complete[:count]:
            tasks=['path','stale','duplicate','valid','stop','takeover','cancel','bus','identity','deny','space']
            if k==2:tasks+=['pose','route']
            for stage,t,items in [('await',r['begin']-2,['deny','space']),('rise',r['begin']+6,['deny','space','bus','takeover','stop']),
                               ('ready',r['up']+8,tasks),('moving',r['walk']+20,tasks)]:
                out+=[(c,k,stage,t,it) for it in items]
    return out
def verify(name,from_name,src,workers=6):
    work=jobs(read(from_name))
    folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'design.json').write_text(dump(dict(source=sha(mock(src).encode()),jobs=work)))
    with ProcessPoolExecutor(workers,initializer=setup,initargs=(src,)) as p:
        results=list(p.map(fault,work,chunksize=2))
    (folder/'result.json').write_text(dump(results))
    bad=[a for a in results if not a[1]['passed']]
    end=dict(n=len(results),passed=len(results)-len(bad),moving_falls=sum(t[2]=='moving' and a['fall_after'] for t,a in results))
    (folder/'end.json').write_text(dump(end));print(end,bad[:1])
if __name__=='__main__':
    from .integrate import draft
    while not (OUT/'link/end.json').exists():time.sleep(10)
    verify('checks','link',draft())

