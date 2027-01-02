"""Offline causal teacher forks at exactly the fused controller's alert.
Raw velstand cannot reach the final controller or the acceptance harness here.
"""
from .fusion import fused
from .suite import *
from .queries import CACHE
TEACH="""
typedef int (*TrainerR)(const double*,double*,const double*,double*);
static TrainerR advisor;
static int duration;
API void mentor_r(TrainerR f,int len){advisor=f;duration=len;}
"""
def code():
    src=fused().replace('static int step_r(',TEACH+'static int step_r(')
    return src.replace('    emergency(obs,v);','''    emergency(obs,v);
    if(!s[3520])s[3520]=s[3521];
    if(a[3]<duration && advisor(p,s,obs,v))return lockout(s,38);''').replace(
        '    int rc=step_r(p,s,o,u,k);','    s[3521]++;int rc=step_r(p,s,o,u,k);')
def boot(src):
    global scene
    scene=Lab(True,walk=False,source=src)
    scene.dll.mentor_r.argtypes=[ct.c_void_p,ct.c_int]
    scene.dll.mentor_r.restype=None
def simulate(job):
    c,base,n=job
    scene.dll.mentor_r(scene.policies['export'],n)
    data=scene.simulate(c,'test')
    y,z,aux,s,x,seg,off=data
    assert s[9]!=38
    t=int(s[3520])-1
    if t<1:t=c[3]
    # Match inter-controller prefixes and store 20 ms foot, body and motor signals.
    w=np.zeros((55,81),'f');sl=slice(t-4,t+51)
    obs=np.c_[y[:,16:50],np.vstack([np.zeros(14),y[:-1,50:64]]),x[:,:3]]
    a=np.c_[obs,y[:,50:64],y[:,7:9],z[:,-1,12:16],y[:,:7],y[:,15],y[:,94],np.arange(len(y))][sl]
    w[:len(a)]=a
    r=score(c,data);r.update(start=t,pre=sha(y[:t].tobytes()))
    if n==0:assert r['hash']==base['hash']
    return r,w
def study(name='advice',n=1850):
    rows=read('precheck')
    targets=[(c,r['full_base'],r['full_test']) for c,r in rows if c[1]!='stand' and c[-1] and r['full_base']['fall'] and r['full_test']['trigger'] and r['full_base']['at']>c[3]]
    rng=np.random.default_rng(825)
    chosen=[targets[i] for i in rng.permutation(len(targets))[:n]]
    folder=OUT/name;folder.mkdir(exist_ok=False)
    src=code()
    lengths=[0,5,12,28,50]
    (folder/'design.json').write_text(dump(dict(src=sha(src.encode()),lengths=lengths,chosen=len(chosen))))
    f=CACHE/(name+'.npy')
    data=np.lib.format.open_memmap(f,mode='w+',shape=(len(lengths),len(chosen),55,81),dtype='f')
    prefix=[];begin=time.time()
    with ProcessPoolExecutor(8,initializer=boot,initargs=(src,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb') as g:
        for j,d in enumerate(lengths):
            vals=[]
            for i,(r,w) in enumerate(pool.map(simulate,[(c,v,d) for c,b,v in chosen],chunksize=4)):
                c,b,v=chosen[i]
                if not j:prefix.append((r['start'],r['pre']))
                assert prefix[i]==(r['start'],r['pre'])
                g.write((dump([c,d,r])+'\n').encode())
                data[j,i]=w
                vals.append([not r['fall'],r['success'],v['fall'] and not r['fall'],not v['fall'] and r['fall']])
            print('frames',d,len(chosen),np.sum(vals,axis=0),round(time.time()-begin),flush=True)
    data.flush()
    (folder/'end.json').write_text(dump(dict(episodes=data.shape[0]*data.shape[1],archive=sha(data.tobytes()),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
if __name__=='__main__':study()

