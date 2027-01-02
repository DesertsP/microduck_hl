"""Audit actual contacts after the first live corrected target. No controller changes."""
from .statistics import *
def init_rec(src):
    global scene
    scene=Lab(False,full=False,walk=False,source=src)
    code=engine().replace('logbuf[t*4+3]=state[3800];',
        'logbuf[t*4+3]=state[3300];').replace('memcpy(o,d->qpos,7*sizeof(double));',
        'logbuf[t*4+2]=state[3301];memcpy(o,d->qpos,7*sizeof(double));')
    b=native.Sim(scene.rt.physics,native.compile_text('events',code,True),native.shared_library())
    chair(b)
    b.lib.observe.argtypes=[ct.c_void_p];b.lib.observe.restype=None
    b.lib.set_lab.argtypes=[ct.c_void_p]*4;b.lib.set_lab.restype=None
    scene.sims['full']=b
def timeline(item):
    c,previous,record=item
    y,z,log,s,x,seg,off=scene.simulate(c,'test')
    assert sha(y.tobytes())==record['hash']
    counts=log[:,3].astype(int)
    corrected=np.diff(np.r_[0,counts])>0
    start=first(corrected)
    if start<0:raise ValueError(c)
    last=int(np.flatnonzero(corrected)[-1])
    end=min(last+1,len(y))
    elapsed=first(log[:,2]>0)
    force=y[:,7:9]
    feet=z[:,-1,12:16].reshape(len(y),2,2)
    contacts=[]
    axis=np.array([np.cos(c[4]*np.pi/4),np.sin(c[4]*np.pi/4)])
    for side in range(2):
        # Require two unloaded frames followed by two loaded frames.
        clear=(force[:,side]<.2)&(y[:,9+side]==0)
        on=(force[:,side]>1.)
        for h in range(max(2,start+2),end-1):
            if clear[h-2:h].all() and on[h:h+2].all():
                diff=feet[h,side]-feet[start-1,side]
                rel=diff-y[h,:2]+y[start-1,:2]
                contacts.append([h,side,round(float(np.linalg.norm(diff))*1000,2),
                   round(float(rel@axis)*1000,2)])
    contacts.sort()
    swaps=int(switches(support(y)[max(0,start-1):end]))
    return dict(case=c,prior_fell=previous['fall'],saved=previous['fall'] and not record['fall'],
            complete=record['success'],onset=start,lead=(previous['at']-start) if previous['at']>=0 else None,
            end=last,active=int(corrected.sum()),shield=elapsed,swaps=swaps,landings=contacts)
def summarize(name,src,workers=7):
    rows=read(name)
    eligible=[(c,r['full_base'],r['full_test']) for c,r in rows if r['full_test']['trigger']>0 and c[-1]]
    with ProcessPoolExecutor(workers,initializer=init_rec,initargs=(src,)) as p:
        records=list(p.map(timeline,eligible,chunksize=4))
    def stats(a):
        landed=[z for z in a if z['landings']]
        return dict(n=len(a),onset_ms=quant([(z['onset']-z['case'][3])*20 for z in a]),
          swaps=Counter(str(min(z['swaps'],3)) for z in a),
          confirmed=Counter(str(min(len(z['landings']),3)) for z in a),
          landing_ms=quant([20*(z['landings'][0][0]-z['onset']) for z in landed]),
          landing_mm=quant([z['landings'][0][2] for z in landed]),
          relative_mm=quant([z['landings'][0][3] for z in landed]),
          start_before=sum(z['onset']<z['case'][3] for z in a),shield=sum(z['shield']>=0 for z in a))
    saved=[z for z in records if z['saved']]
    after=[z for z in saved if z['onset']>=z['case'][3]]
    summary=dict(all=stats(records),saved=stats(saved),after=stats(after),moving=stats([z for z in after if z['case'][1]!='stand']))
    (OUT/name/'events.json').write_text(dump(summary))
    with gzip.open(OUT/name/'events.jsonl.gz','xb') as f:
        for r in records:f.write((dump(r)+'\n').encode())
    print(summary['after'])
if __name__=='__main__':
    from .finalsuite import restore
    summarize(sys.argv[1],restore())


