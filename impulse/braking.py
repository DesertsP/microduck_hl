"""Test earlier balance corrections only after the resumed task has stopped."""
from .resume_search import meets
from .recovery import *
from .dynamic import dynamic,fixed,learned
def brake(src,threshold=None):
    key='    double m=observed?margin_r(x):-50.;'
    section='''    /* Braking during a resumed mission may require another balance
       correction. Command stays zero; the supervisor never revives a task. */
    int brake=s[3600]==4. && tilt>.055;
    if(brake)idle=1;
'''
    assert key in src
    if threshold is None:
        decl='''static double extra_r=1.;
API void parameter_r(double k){extra_r=k;}
'''
        src=src.replace('static int step_r(',decl+'static int step_r(')
        value='extra_r'
    else:value='('+str(threshold)+')'
    return src.replace(key,section+key).replace('idle?vote>k[23]',f'idle?vote>(brake?{value}:k[23])')
def init(src):
    global w
    w=Sequence(src)
    w.dll.parameter_r.argtypes=[ct.c_double];w.dll.parameter_r.restype=None
def replay(job):
    c,k,q=job
    w.dll.parameter_r(q)
    r,_=entry(c,k,'ok','test',w)
    return [c,k,q,r]
def run(name,rows,params,src,workers):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'design.json').write_text(dump(dict(rows=rows,params=params,sha=sha(mock(src).encode()))))
    begin=time.time()
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as p,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for q in params:
            data=list(p.map(replay,[(c,k,q) for c,k in rows],chunksize=3))
            for r in data:f.write((dump(r)+'\n').encode())
            print(name,q,sum(r['relapse']>=0 for c,k,v,r in data),sum(meets(c,k,r) for c,k,v,r in data),
                  sum(r['upright'] for c,k,v,r in data),round(time.time()-begin),flush=True)
    (folder/'end.json').write_text(dump(dict(episodes=len(rows)*len(params),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
def develop():
    rows=read('restore3')
    trials=[(c,k) for c,k,f,a in rows if a['test']['relapse']>=0]
    trials.extend([(c,k) for c,k,f,a in rows if a['test']['walk']>=0 and a['test']['relapse']<0 and c[0]%6==0])
    src=brake(locked(dynamic(extra=fixed(learned('care2'))),FORECAST))
    run('brake1',trials,[-6.,-3.,-1.,0.,.7,1.3,2.,2.7],src,4)
if __name__=='__main__':develop()

