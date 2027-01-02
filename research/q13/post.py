"""Run final counterfactuals on locked historical plant ensembles.
Baseline rows must match. Neither plant nor policy is selected here.
"""
from .arena import *
from . import delivery as E,cross as C,uncertainty as U
def run(n):
    tags=['distribution01','timing01','coupled02']
    d=TMP/sys.argv[2]
    d.mkdir(exist_ok=False)
    jobs=[]
    pre={}
    hashes={}
    for tag in tags:
        h=HERE/'balance'/tag
        locks=json.load(open(h/'lock.json'))
        if tag=='distribution01':
            p=json.load(open(h/'input.json'))
            plants=[(j,p[j]) for j in locks]
        else:plants=list(enumerate(locks))
        hashes[tag]=[fingerprint(h/'lock.json'),fingerprint(h/'pre.gz')]
        for key,g in map(json.loads,gzip.open(h/'pre.gz')):
            pre[tag,*key]=g
        for j,a in plants:
            for i in [0,1]:jobs.append(((tag,j),i,a))
    assert len(pre)==len(jobs)
    (d/'plan.json').write_text(json.dumps(dict(archives=hashes,model=MODEL,scale=1,filter=[.5,.7],hz=50,
        source=sha(E.payload()),script=fingerprint(__file__),n=len(jobs))))
    def trials():
        if n==1:
            C.prepare(True)
            yield from map(U.one,jobs)
        else:
            with ProcessPoolExecutor(n,initializer=C.prepare,initargs=(True,)) as pool:
                yield from pool.map(U.one,jobs,chunksize=3)
    with gzip.open(d/'stats.gz','xt') as f:
        for k,(key,v) in enumerate(trials(),1):
            i,(tag,j)=key
            assert pre[tag,i,j]=={n:v[n] for n in BASES},(tag,i,j)
            f.write(json.dumps([[tag,i,j],v],allow_nan=False)+'\n')
            if not k%200:print(tag,k,flush=True)
    assert k==len(pre)
    (d/'end.json').write_text(json.dumps(dict(n=k,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(int(sys.argv[1]))
