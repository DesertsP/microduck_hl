"""Post-test time censoring check. Never pooled with independent primary estimates."""
from .arena import *
from . import final as J,panel as D,arena as A,delivery as E
EXTRA=200
def setup():
    J.setup('original',None)
    lab=D.lab
    gen=lab.inputs
    def extended(seed,n,vx,noise):
        x,z=gen(seed,n,vx,noise)
        longer,_=gen(seed,n+EXTRA,vx,noise)
        longer[:n]=x
        return longer,z
    lab.inputs=extended
    def wrap(fn):
        def check(*args):
            a=fn(*args)
            hashes.append(hashlib.sha256(a[:-EXTRA].tobytes()).hexdigest())
            return a
        return check
    A.raw=wrap(A.raw)
    A.session=wrap(A.session)
def trial(job):
    global hashes
    k,names,prev=job
    hashes=[]
    _,g=D.one((k,names))
    assert hashes==prev,(k,hashes,prev)
    return k,g
def jobs():
    for k,g in read('final01original'):
        if k[3]=='base' and k[5]==0 and k[2]==False and k[4] in ('wood','mat','patch'):
            yield k,list(g),[v['hash'] for v in g.values()]
def run(n):
    if n==0:
        setup()
        import itertools
        for job in itertools.islice(jobs(),9):trial(job)
        print('45 prefixes exact')
        return
    tasks=list(jobs())
    assert len(tasks)==1920
    d=TMP/'tail01';d.mkdir(exist_ok=False)
    (d/'plan.json').write_text(json.dumps(dict(extra=EXTRA,keys=[t[0] for t in tasks],model=MODEL,scale=1,
        filter=[.5,.7],hz=50,source=sha(E.payload()),driver=fingerprint(__file__),parent=fingerprint(TMP/'final01original/stats.gz'))))
    with ProcessPoolExecutor(n,initializer=setup) as pool,gzip.open(d/'stats.gz','xt',compresslevel=3) as f:
        for i,row in enumerate(pool.map(trial,tasks,chunksize=3),1):
            f.write(json.dumps(row,allow_nan=False)+'\n')
            if not i%400:print(i,flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(int(sys.argv[1]))
