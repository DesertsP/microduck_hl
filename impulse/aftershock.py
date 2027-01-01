"""Second pushes at observed stages, paired with the identical undisturbed prefix.
Only the candidate provides all four service stages. Time of a second push belongs
to the offline experiment. Never used as an observation or to adjust a parameter.
"""
from .finalsuite import restore,now
from .recovery import Sequence,packet,entry
from .statistics import *

LEVELS=(.1,.24,.4)
def init_worker(src):
    global lab
    lab=Sequence(src)
def evaluate(row):
    c,k,f,actors=row
    b,(orig,z,log,x)=entry(c,k,f,'test',lab)
    assert b==actors['test']
    stages={}
    rise=first(log[:,0]==5)
    if rise>=0 and log[rise+90,0]==5:stages['rise']=rise+90
    if b['up']>=0 and log[b['up']+10,1]==2:stages['ready']=b['up']+10
    if b['walk']>=0 and log[b['walk']+40,1]==3:stages['moving']=b['walk']+40
    if b['halt']>=0 and b['halt']+15<len(log) and log[b['halt']+15,1]==4:stages['stopped']=b['halt']+15
    angle=(c[0]%8)*np.pi/4
    res=[]
    for name,t in stages.items():
        for q in LEVELS:
            def inject(x,config,drop,zero):
                packet(c,k,f)(x,config,drop,zero)
                assert not x[t:t+5,7:10].any()
                x[t:t+5,7:10]=[np.cos(angle)*10*q,np.sin(angle)*10*q,0.]
            y,v,u,s,x,seg,off=lab.simulate(c,'test',length=1075,extra=inject)
            assert np.array_equal(y[:t],orig[:t])
            fell=((v[:,:,9]<.07)|(v[:,:,10]<2**-.5)).any(1)
            locked=first(u[:,1]==5)
            up=first(u[:,0]==6)
            go=first(u[:,1]==3)
            retry=bool(up>=0 and ((u[up:,0]>=2)&(u[up:,0]<=5)).any())
            wrote=bool(locked>=0 and np.any((y[locked:,15].astype(int)&16)==0))
            res.append(dict(stage=name,at=t,level=q,axis=c[0]%8,
                rose=up>=0,lost=b['up']>=0 and up<0,gained=b['up']<0 and up>=0,
                fell=bool(up>=0 and fell[max(up,t):].any()),resumed=go>=0,
                locked=locked>=0,reason=int(s[9]),retry=retry,wrote_after_lock=wrote,
                at_rest=bool((angles(y)[0][-25:]<8).all()),
                unexpected_go=(name=='stopped' and bool((u[t:,1]==3).any())) or
                   (c[1] in ('stand','stop') and go>=0),
                jump=round(float(np.abs(np.diff(y[t-1:,78:92],axis=0)).max()),5),
                prefix=sha(y[:t].tobytes()),hash=sha(y.tobytes())))
    return c,k,res
def main(name):
    src=restore()
    cases=[q for q in read(name+'_task') if q[-1]['test']['begin']>=0]
    folder=OUT/(name+'_aftershock');folder.mkdir(exist_ok=False)
    (folder/'design.json').write_text(dump(dict(source=sha(src.encode()),parent=name+'_task',
      group='all candidate get-up attempts',n=len(cases),levels=LEVELS,start=now())))
    groups=defaultdict(Counter)
    with ProcessPoolExecutor(8,initializer=init_worker,initargs=(src,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for i,result in enumerate(pool.map(evaluate,cases,chunksize=2)):
            f.write((dump(result)+'\n').encode())
            for r in result[2]:
                key=r['stage']+'_'+str(r['level'])
                groups[key].update(n=1,large_jump=int(r['jump']>.3901),**{j:int(v) for j,v in r.items() if isinstance(v,bool)})
            if i%50==49:print(i+1,flush=True)
    meta=dict(summary=groups,episodes=sum(v['n'] for v in groups.values()),references=len(cases),
        sha256=sha((folder/'pairs.jsonl.gz').read_bytes()),end=now())
    (folder/'end.json').write_text(dump(meta))
    print(meta['episodes'],meta['end'])
if __name__=='__main__':main(sys.argv[1])
