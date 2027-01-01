"""Late diagnostic. A only through 0.98 s; fixed encoder kernel, fractional IMU.
No measured motion inputs after the pre-sit state. No event labels in scoring.
"""
from .arena import *
from . import timing as T,coupled as Q,cross as C,uncertainty as U,delivery as E
F=T.F
def evaluate(par):
    y,_=F.run(0,par,last=50)
    r=F.r
    ref=r.real[r.T-166:r.T+50]
    def pitch(a):return np.degrees(np.arctan2(a[:,14],-a[:,16]))
    def rms(x):return float(np.sqrt(np.mean(x*x)))
    def error(sl):
        u,z=y[sl],ref[sl]
        return [rms(np.degrees(u[:,:14]-z[:,:14])),rms(pitch(u)-pitch(z)),rms(u[:,18]-z[:,18])]
    a,b,c=map(error,[slice(50,166),slice(166,196),slice(196,216)])
    value=sum(w*np.dot(v,[.33,.47,1.2]) for v,w in zip([a,b,c],[.7,1.,1.]))
    return value,a,b,c
def proposal(rng,v,s):
    a=Q.bounded(T.propose(rng,v,s))
    for k in ['gravity_delay','gyro_delay']:
        a[k]=round(float(np.clip(v[k]+s*rng.normal(),0,1) if k in v else rng.uniform()),5)
    return a
def fit(d):
    anchors=json.load(open(HERE/'balance/coupled02/lock.json'))
    rng=np.random.default_rng(173903)
    base=[anchors[-1]]+anchors[:-1]+list(map(Q.bounded,U.make(64)))
    results=[]
    for i in range(18):
        s=.52*.13**(i/17)
        proposals=base if not i else [proposal(rng,top[int(rng.integers(len(top)))],s) for _ in range(94)]
        rows=[(x,evaluate(x)) for x in proposals]
        with gzip.open(d/f'fit{i:02}.gz','xt') as f:json.dump(rows,f)
        results.extend(rows);results.sort(key=lambda z:z[1][0])
        top=[x for x,cost in results[:12]]
        print(i,round(results[0][1][0],3),flush=True)
    out=[]
    for x,cost in results:
        if all(sum(((x[k]-a[k])/F.radius[k])**2 for k in F.radius if k!='imu')>.09 for a in out):out.append(x)
        if len(out)==64:break
    (d/'lock.json').write_text(json.dumps(out+[base[0]]))
def run():
    d=TMP/'phasefit01';d.mkdir(exist_ok=False)
    (d/'plan.json').write_text(json.dumps(dict(driver=fingerprint(__file__),engine=fingerprint(F.__file__),
       model=MODEL,hz=50,filter=[.5,.7],scale=1,source=sha(E.payload()),label='A sit to frame 49 only')))
    C.prepare(False)
    fit(d)
    E.bind()
    C.actors.append('student')
    with gzip.open(d/'stats.gz','xt') as f:
        for j,p in enumerate(json.load(open(d/'lock.json'))):
            for i in [0,1]:f.write(json.dumps(U.one((j,i,p)),allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=(j+1)*2,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run()
