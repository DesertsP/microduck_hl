"""Late-state rescue tests, explicitly not natural reproduction.
Reconstruct each policy's history with real past sensors only; do not replace
the actuator queue with imagined commands in the primary comparison.
"""
from .arena import *
from . import natural as N,delivery as E
def prepare(t):
    r=N.r
    state=np.zeros(4096);u=np.zeros(14);cmd=[]
    for i in range(-150-N.wait,t):
        u,rc=N.L.act(state,i,r.real[r.T+i],r.x['w'][r.T+i],u)
        assert rc==0,(N.L.actor,i)
        cmd.append(u+r.home)
    return state,u,np.asarray(cmd)
def cases():
    for i,starts in enumerate([[0,10,20,30,40,50,55,60,65,70,75,80],[0,10,20,30,35,40,45,50,55,58]]):
        for cfg in ['stock','new']:
            for t in starts:
                for mode in ['diff','native','zero']:
                    for own in [False,True]:yield i,cfg,t,mode,own
def replay(key):
    i,cfg,t,mode,own=key
    N.use(i)
    N.r.prime=prepare
    out={}
    for actor in BASES+['student']:
        v,y=N.p.run(actor,N.r.pars[cfg],t,mode=mode,own=own)
        v['start']=hashlib.sha256(y[0].tobytes()).hexdigest()
        out[actor]=v
    assert len({v['start'] for v in out.values()})==1
    return key,out
def run(tag):
    N.initialize()
    E.bind()
    d=TMP/tag;d.mkdir(exist_ok=False)
    keys=list(cases())
    (d/'plan.json').write_text(json.dumps(dict(keys=keys,source=sha(E.payload()),model=MODEL,scale=1,
        filter=[.5,.7],hz=50,script=fingerprint(__file__),handoff='joint for joint+student, q12 otherwise')))
    with gzip.open(d/'stats.gz','xt') as f:
        for j,key in enumerate(keys,1):
            f.write(json.dumps(replay(key),allow_nan=False)+'\n')
            if j%40==0:print(j,flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=j,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(sys.argv[1])
