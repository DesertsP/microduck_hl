"""Development grid for physically successful task continuation, including braking."""
from .recovery import *
from .dynamic import dynamic,learned,fixed
def served(src):
    extra="""
static double resume_gain[4]={16.,1.,1.,1.};
API void speed_r(const double*k){memcpy(resume_gain,k,sizeof(resume_gain));}
"""
    template=cfile('initial')
    return extra+template.replace('(r[9]+1.)*.0625','(r[9]+1.)/resume_gain[0]').replace('for(int j=48;j<=50;j++)o[j]*=f;',
         '''o[48]*=f*resume_gain[1];
            o[49]*=f*resume_gain[2];o[50]*=f*resume_gain[3];''')
def init(src):
    global scene
    import impulse.recovery as rec
    rec.service=lambda src:src+'\n'+served(src)
    scene=Sequence(src)
    scene.dll.speed_r.argtypes=[ct.c_void_p];scene.dll.speed_r.restype=None
def run_one(job):
    c,k,param=job
    cfg=np.array(param,'d')
    scene.dll.speed_r(cfg.ctypes.data)
    r,_=entry(c,k,'ok','test',scene)
    return c,k,param,r
def meets(c,k,r):
    if r['relapse']>=0 or r['walk']<0 or r['steps']<1 or not r['upright'] or r['elapsed']<50:return False
    t=c[1]
    if k==2:return r['dx']>.05 and r['turn']*(1 if c[0]%2 else -1)>0
    if t=='back':return r['dx']<-.04
    if t.startswith('turn'):return (1 if t.endswith('L') else -1)*r['turn']>.25
    if t.startswith('side'):return (1 if t.endswith('L') else -1)*r['dy']>.025
    return r['dx']>.06
def search(src,name,configs,workers):
    trials=[(c,k) for c,k,f,r in read('restore2') if r['test']['walk']>=0]
    folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'design.json').write_text(dump(dict(trials=trials,configs=configs,src=sha((src+served(src)).encode()))))
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as p,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for param in configs:
            data=list(p.map(run_one,[(c,k,param) for c,k in trials],chunksize=3))
            for row in data:f.write((dump(row)+'\n').encode())
            print(param,[(sum(r['relapse']>=0 for c,k,g,r in data if k==kind),sum(meets(c,k,r) for c,k,g,r in data if k==kind)) for kind in (1,2)],round(time.time()-start),flush=True)
    (folder/'end.json').write_text(dump(dict(episodes=len(configs)*len(trials),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
if __name__=='__main__':
    src=locked(dynamic(extra=fixed(learned('care1'))),FORECAST)
    search(src,'resume_grid',[[t,v,1.,w] for t,v,w in [(16,1,1),(1,1,1),(5,.88,1),(12,.88,.8),
        (8,.76,.72),(24,.76,.72),(4,.68,.65),(32,.9,1),(8,1,1),(24,1,1),(16,.81,.95),(3,.81,.82)]],3)



