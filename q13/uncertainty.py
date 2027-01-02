"""No outcome-conditioned parameters. Propagate signed mounting, head/torso
mass distribution and sensor timing uncertainty with identical plants in A/B.
"""
from . import fit_down as F
from .cross import prepare,metrics
from .arena import *
def make(n):
    rng=np.random.default_rng(580119)
    fir=json.loads((HERE/'balance/velocity01/plan.json').read_bytes())['velocity']
    for i in range(n):
        a=F.prior.copy()
        # Each pair shares all other factors. Antithetic values for static offsets.
        draws={k:rng.uniform(-1.,1.) for k in F.prior}
        a.update({k:round(a[k]+draws[k]*F.radius[k]*.75,5) for k in ['kp','fr','arm','res','hf','ha','sole','hull','kfr','afr','brake']})
        a.update(load=round(rng.uniform(),4),imu=int(rng.integers(2)),lag=int(rng.integers(2,6)),volt=6.7 if i%2 else 7.)
        if i%3!=0:a.update(fir=fir)
        for sign in [1.,-1.]:
            b=dict(a)
            b.update({k:round(draws[k]*F.radius[k]*sign,6) for k in ['mount','hip','knee','ankle','side','root','toe']})
            yield b
def descend(job):
    j,a=job
    return [j,F.score(a,0),F.score(a,1)]
def produce(tag,n,workers,keep):
    d=TMP/tag;d.mkdir(exist_ok=False)
    plants=list(make(n))
    (d/'input.json').write_text(json.dumps(plants))
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=F.init) as pool,gzip.open(d/'scores.gz','xt') as f:
        pre=[]
        for k,z in enumerate(pool.map(descend,enumerate(plants),chunksize=8),1):
            pre.append(z)
            f.write(json.dumps(z)+'\n')
            if k%500==0:print(tag,k,round(time.time()-start),flush=True)
    # Lock selection before reading or generating any rise prediction.
    groups=[]
    for tim in [False,True]:
        eligible=[z for z in pre if ('fir' in plants[z[0]])==tim and z[1][2] is None and z[2][2] is None]
        eligible.sort(key=lambda v:v[1][0]+v[2][0])
        groups.extend(row[0] for row in eligible[:keep])
    assert len(groups)==keep*2
    (d/'lock.json').write_text(json.dumps(groups))
def one(item):
    j,i,a=item
    from . import cross
    out={}
    for name in cross.actors:
        y,f=F.run(i,a,name,last=300)
        m=metrics(i,y,f)
        if f is not None:m['stable']=False
        else:m['stable']=bool(m['fall'] is None and m['tail']<8)
        out[name]=m
    return [i,j],out
def test(tag,workers,release=False):
    d=TMP/tag
    keys=json.loads((d/'lock.json').read_bytes())
    plants=json.loads((d/'input.json').read_bytes())
    label='post' if release else 'pre'
    jobs=[(j,i,plants[j]) for j in keys for i in [0,1]]
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=prepare,initargs=(release,)) as pool,gzip.open(d/(label+'.gz'),'xt') as f:
        for k,row in enumerate(pool.map(one,jobs,chunksize=3),1):
            f.write(json.dumps(row)+'\n')
            if k%200==0:print(tag,k,round(time.time()-start),flush=True)
    (d/(label+'.json')).write_text(json.dumps(dict(n=k,keys=fingerprint(d/'lock.json'),digest=fingerprint(d/(label+'.gz')),model=MODEL)))
if __name__=='__main__':
    if sys.argv[1]=='fit':
        produce('distribution01',2048,4,256)
        test('distribution01',4)
    else:test('distribution01',int(sys.argv[2]),True)
