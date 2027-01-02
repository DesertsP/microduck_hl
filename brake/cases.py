"""Historical post-test diagnosis only. Never used in search or final scores."""
from q13 import arena as A,final as J,panel as D
from q13.arena import *
OUT=ROOT/'local/brake'
PUB=HERE/'balance'
def jobs():
    src=A.read('final01push',PUB)
    pos=[(k,g) for k,g in src if k[-1]>0 and g['teacher_joint']['done']]
    adverse=[(k,g)for k,g in pos if g['student']['fall']]
    assert len(adverse)==99 and sum(g['student']['tick']>=200 for k,g in adverse)==85
    pool=[(k,g) for k,g in pos if g['student']['done']]
    for k,g in adverse:
        def score(item):
            m,h=item
            return (m[4]!=k[4],abs(m[8]-k[8]),abs(m[7]-k[7]),m[6]!=k[6],m[5]!=k[5],m[1]!=k[1])
        other=min(pool,key=score)
        pool.remove(other)
        yield k,g
        yield other
def run(tag):
    batch=list(jobs())
    J.setup('original',None)
    dest=OUT/tag;dest.mkdir(parents=True,exist_ok=False)
    meta=dict(model=MODEL,scale=1,filter=[.5,.7],hz=50,source=sha(J.E.payload()),keys=[k for k,g in batch],
        parent=fingerprint(PUB/'final01push/stats.gz'),script=fingerprint(__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (dest/'plan.json').write_text(json.dumps(meta))
    traces=[]
    def bind(fn):
        def record(*args):
            y=fn(*args)
            traces.append(y.copy())
            return y
        return record
    A.raw=bind(A.raw);A.session=bind(A.session)
    start=time.time()
    with gzip.open(dest/'stats.gz','xt') as f:
        for i,(k,expect) in enumerate(batch):
            traces.clear()
            _,out=D.one((k,list(expect)))
            assert len(traces)==len(out)==5
            for n,z in out.items():
                for field in ['hash','fall','tick','done','refused','prefix']:
                    assert z[field]==expect[n][field],(k,n,field)
            short=np.stack([v[-300:] for v in traces])
            if not i:
                arr=np.lib.format.open_memmap(dest/'traces.npy',mode='w+',dtype='f',shape=(len(batch),*short.shape))
                print(short.shape,flush=True)
            arr[i]=short
            f.write(json.dumps((k,out),allow_nan=False)+'\n')
            if i%20==0:print(i,round(time.time()-start,1),flush=True)
    arr.flush()
    (dest/'end.json').write_text(json.dumps(dict(n=len(batch),sha=fingerprint(dest/'stats.gz'),traces=fingerprint(dest/'traces.npy'))))
if __name__=='__main__':run(sys.argv[1])
