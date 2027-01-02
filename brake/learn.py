"""Offline data generation. Query at student as well as successful teacher states."""
from . import bench as H
from .screen import front
from .bench import *
def examples(tag,keys):
    # Build from fresh development individuals. Recompute teacher labels offline.
    J.setup('original',None)
    d=OUT/tag;d.mkdir(parents=True,exist_ok=False)
    info=dict(model=MODEL,scale=1,hz=50,filter=[.5,.7],keys=keys,names=NAMES,base=sha(PARENT()),
        script=fingerprint(__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (d/'plan.json').write_text(json.dumps(info))
    traces=[]
    def wrap(fn):
        def record(*args):
            y=fn(*args)
            traces.append(y)
            return y
        return record
    A.raw=wrap(A.raw);A.session=wrap(A.session)
    start=time.time()
    with gzip.open(d/'stats.gz','xt') as f,gzip.open(d/'examples.gz','wb',compresslevel=1) as train:
        count=0
        for i,k in enumerate(keys):
            traces.clear()
            _,g=D.one((k,NAMES))
            for idx in [3,4]:
                a=g[NAMES[idx]];y=traces[idx]
                t0=len(y)-300
                stop=min(235 if idx==4 else 200,a['tick'] if a['fall'] else 300)
                z=[]
                for t in range(max(18,k[7]-15),stop):
                    j=t+t0
                    if y[j,19]<-.10 or y[j,21]>-.86:continue
                    x=np.zeros(61,'f')
                    x[:34]=y[j,16:50];x[34:48]=y[j-1,50:64]
                    raw=A.network(x).copy()
                    if idx==3 and not a['refused']:assert np.max(abs(y[j,50:64]-raw))<2.e-5
                    z.append(np.r_[i,idx,t,int(a['done']),x[:48],raw,y[j,50:64]])
                if z:
                    train.write(np.array(z,dtype='<f4').tobytes());count+=len(z)
            f.write(json.dumps([k,g],allow_nan=False)+'\n')
            if i%32==0:print(i,count,round(time.time()-start,2),flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=len(keys),rows=count,sha=fingerprint(d/'stats.gz'),samples=fingerprint(d/'examples.gz'))))
if __name__=='__main__':examples(sys.argv[1],front(int(sys.argv[2]),int(sys.argv[3])))
