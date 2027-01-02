from .blind import *
from . import audit
from advance.reward import motion as gain
def one(item):
    c,k=item
    data=[]
    for v,actor in [(SOFT,'test'),(k,'test'),(SOFT,'execution')]:
        setp(v)
        sim=j.lab.sims['full']
        s=np.empty((350,3))
        sim.lib.navigator(s.ctypes.data,j.KEYS.index(actor),1,c[3])
        sim.lib.set_capture(None)
        if actor=='test':j.lab.policies['test']=j.lab.dll.candidate
        d=j.lab.simulate(c,actor)
        r=j.score(c,d)
        before=gain(d[0],c[3]-21,c[3]-1,j.COMMANDS[c[1]])
        data.append(dict(fall=r['fall'],success=r['success'],phase=r['phase'],at5=r['at5'],
            gain=before['gain'],prefix=r['prefix'],hash=r['hash']))
    return ['light',c],data
def run():
    sys.path.insert(0,str(root.parent))
    k=verify()
    cases=[(*c[:5],w,c[-1])for c in j.grid(113100000,5184,[.14,.24])if c[1] in j.TASKS[1:-1] for w in (j.WAVES if c[-1] else ['hit'])]
    with ProcessPoolExecutor(12,initializer=setup)as pool,gzip.open(archive/'weak.gz','xt',compresslevel=3)as f:
        for i,v in enumerate(pool.map(one,((c,k)for c in cases),chunksize=5)):
            f.write(json.dumps(v,default=float)+'\n')
            if i%2000==0:print(i,dt.datetime.now(),flush=True)
def counts():
    rows=audit.load('weak')
    assert len(rows)==28224
    prefixes={}
    for (_,c),arm in rows:
        for i,v in enumerate(arm):
            assert prefixes.setdefault((c[0],i),v['prefix'])==v['prefix']
    r={}
    for level in (0,.14,.24):
        sub=[v for v in rows if v[0][1][-1]==level]
        r[str(level)]=dict(n=len(sub),fall=[sum(x['fall']for x in a) for a in zip(*(t for c,t in sub))],
            ci=audit.ci(sub,lambda w:w['fall'],lambda job:job[1][0],2),
            before=[audit.quant([v['gain']for v in a])for a in zip(*(t for c,t in sub))],
            pairs=[[sum(t[1]['fall']and not t[i]['fall']for c,t in sub),sum(t[i]['fall']and not t[1]['fall']for c,t in sub)]for i in [0,2]])
    return r
if __name__=='__main__':
    if sys.argv[1]=='run':run()
    print(counts())
