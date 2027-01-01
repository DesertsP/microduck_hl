"""Post-hoc sensitivity around two known timing hits, NEVER plant selection.
No fitting. All laws remain frozen. Keep rows in generation order, not score order.
"""
from .arena import *
from . import fit_down as F,cross as C,uncertainty as U,delivery as E
def neighbors():
    pars=json.load(open(TMP/'phasefit01/lock.json'))
    rng=np.random.default_rng(590014)
    limits=dict(F.radius,gravity_delay=.8,gyro_delay=.8,servo=.2,kservo=.14,resist=.28,el=.45)
    limits.pop('lag');limits.pop('imu')
    for index in [5,52]:
        base=pars[index]
        yield (index,'center'),base
        for j in range(48):
            delta={k:radius*rng.uniform(-1.,1.)*(.03 if j<24 else .10) for k,radius in limits.items()}
            for sign in [-1,1]:
                v={k:round(base[k]+sign*dx,7) for k,dx in delta.items()}
                for k in ('gravity_delay','gyro_delay','servo','kservo','el','load','resist'):
                    v[k]=min(1.,max(0.,v[k]))
                yield (index,f'{j}_{sign}'),dict(base,**v)
        for k,s in [('lag',1),('ankle',.12),('mount',.12),('root',.00035),('gravity_delay',.1),('gyro_delay',.1),('kp',.012),('sole',.04)]:
            for sign in [-1,1]:
                a=base[k]+s*sign
                if (k=='lag' and a<1) or (k.endswith('delay') and not 0<=a<=1):continue
                yield (index,k+str(sign)),dict(base,**{k:a})
def test(i,j,a):
    out={}
    for actor in C.actors:
        y,f=F.run(i,a,actor,last=300)
        r=F.r
        m=C.metrics(i,y,f)
        m['stable']=bool(f is None and m['fall'] is None and m['tail']<8)
        if actor=='q12':
            h=[91,59][i]
            ref=r.real[r.T:r.T+h]
            def pitch(z):return np.degrees(np.arctan2(z[:,14],-z[:,16]))
            g=y[150+F.N.wait:][:h]
            first=np.flatnonzero(pitch(ref)<-8.)
            actual=int(first[0]) if len(first) else None
            m['early_delta']=None if m['early'] is None or actual is None else m['early']-actual
            m['end_delta']=round(float(pitch(g)[-1]-pitch(ref)[-1]),3)
            m['peak_delta']=round(float(pitch(g).min()-pitch(ref).min()),3)
            m['aligned']=bool(m['angle']<=3 and m['gyro']<=.5 and m['q']<=4
               and abs(m['end_delta'])<=[8,4][i] and m['early_delta'] is not None and abs(m['early_delta'])<=5)
        out[actor]=m
    return [i,j],out
def launch(tag):
    d=TMP/tag;d.mkdir(exist_ok=False)
    opts=list(neighbors())
    (d/'plan.json').write_text(json.dumps(dict(params=opts,source=sha(E.payload()),model=MODEL,hz=50,
       filter=[.5,.7],scale=1,script=fingerprint(__file__),parent=fingerprint(TMP/'phasefit01/lock.json'))))
    center={(i,j):v for (i,j),v in map(json.loads,gzip.open(TMP/'phasefit01/stats.gz'))}
    C.prepare(True)
    with gzip.open(d/'stats.gz','xt') as f:
        for z,(j,a) in enumerate(opts):
            for i in [0,1]:
                key,g=test(i,j,a)
                if j[1]=='center':
                    for actor,prev in center[i,j[0]].items():
                        assert all(g[actor][k]==v for k,v in prev.items())
                f.write(json.dumps([key,g])+'\n')
            if z%25==0:print(z,flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=len(opts)*2,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':launch(sys.argv[1])
