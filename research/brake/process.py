"""Temporal error audit on stored prefix locks and prespecified sensitivity cases."""
from .plant import *
from q13 import nearfits as M
def neighbors(pars,n):
    for i,p in enumerate(pars):yield (i,'fit'),p
    rng=np.random.default_rng(1984663)
    base=pars[0]
    limits=dict(F.radius,gravity_delay=.8,gyro_delay=.8,servo=.2,kservo=.14,resist=.28,el=.45)
    limits.pop('imu');limits.pop('lag')
    for i in range(n):
        delta={k:radius*rng.uniform(-1.,1.)*(.015 if i<n//2 else .055) for k,radius in limits.items()}
        for sign in (-1,1):
            a={k:round(base[k]+sign*x,8) for k,x in delta.items()}
            for k in ('gravity_delay','gyro_delay','servo','kservo','el','load','resist'):
                a[k]=max(0.,min(1.,a[k]))
            yield (0,f'local{i}/{sign}'),dict(base,**a)
    for key,dx in [('lag',1),('root',.0002),('kservo',.055),('servo',.045),('ankle',.1),('knee',.1),('mount',.12),('sole',.08),('gravity_delay',.13),('gyro_delay',.13),('load',.1),('blend',.22),('kp',.01),('res',.02)]:
        for sign in (-1,1):
            v=base[key]+sign*dx
            if key=='lag' and v<1:continue
            if key in ['gravity_delay','gyro_delay','load','servo','kservo','blend'] and not 0<=v<=1:continue
            yield (0,key+str(sign)),dict(base,**{key:v})
def one(item):
    i,j,p=item
    return M.test(i,j,p)
def launch(src,tag,n):
    d=OUT/tag;d.mkdir(exist_ok=False)
    parent=OUT/src
    choices=list(neighbors(json.loads((parent/'lock.json').read_bytes()),48))
    (d/'plan.json').write_text(json.dumps(dict(model=MODEL,scale=1,hz=50,filter=[.5,.7],source=sha(J.E.payload()),
        parent=fingerprint(parent/'lock.json'),cases=choices,driver=fingerprint(__file__))))
    jobs=[(i,j,p)for j,p in choices for i in [0,1]]
    ref={(i,j):g for (i,j),g in read(src,OUT)}
    with ProcessPoolExecutor(n,initializer=C.prepare,initargs=(True,))as pool,gzip.open(d/'stats.gz','xt') as h:
        for k,(key,g) in enumerate(pool.map(one,jobs,chunksize=2),1):
            i,(j,label)=key
            if label=='fit':
                for name,m in ref[i,j].items():
                    for field,v in m.items():assert g[name][field]==v,(key,name,field)
            h.write(json.dumps([key,g],allow_nan=False)+'\n')
            if k%64==0:print(k,flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=k,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':launch(sys.argv[1],sys.argv[2],int(sys.argv[3]))
