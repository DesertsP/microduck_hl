"""Phase curves on predeclared prefix of routine cases. Only simulated signals."""
from .arena import *
from . import arena as A,final as J,panel as D,delivery as E
def init():
    J.setup('original',None)
    def wrap(fn):
        def run(*args):
            y=fn(*args)
            z=y
            y=z[230*int(prior):]
            q=y[:,3:7]
            pitch=np.degrees(np.arctan2(2*(q[:,0]*q[:,2]-q[:,1]*q[:,3]),1-2*(q[:,1]**2+q[:,2]**2)))
            values.append(np.column_stack([(y[:,2]-y[49,2])*1000,pitch,
               np.degrees(y[:,[24,25,26,27,28,34]]),y[:,7:9],(y[:,95]-y[49,95])*1000,y[:,17]]))
            return z
        return run
    A.raw=wrap(A.raw)
    A.session=wrap(A.session)
def one(job):
    global values,prior
    k,ref=job
    prior=k[2]
    values=[]
    _,g=D.one((k,BASES+['teacher_joint','student']))
    for n in ref:assert ref[n]==g[n]['hash']
    return k,np.stack(values)
def run(n):
    d=TMP/'course01';d.mkdir(exist_ok=False)
    rows=[(k,{n:z['hash'] for n,z in g.items()})for k,g in read('final01original')
        if k[0]<12900040 and k[3]=='base' and k[5]!='grid' and k[1] in [16,39]]
    assert len(rows)==160
    (d/'plan.json').write_text(json.dumps(dict(keys=[k for k,g in rows],model=MODEL,source=sha(E.payload()),
        parent=fingerprint(TMP/'final01original/stats.gz'),scale=1,hz=50,filter=[.5,.7],script=fingerprint(__file__))))
    curves={}
    with ProcessPoolExecutor(n,initializer=init) as pool:
        for k,x in pool.map(one,rows,chunksize=2):
            curves.setdefault(k[4]+str(k[1]),[]).append(x)
    report={}
    for group,vals in curves.items():
        assert len(vals)==40
        p=np.round(np.percentile(vals,[10,50,90],axis=0),3)
        report[group]={n:p[:,j].tolist() for j,n in enumerate(rows[0][1])}
    with gzip.open(d/'summary.gz','xt') as f:json.dump(report,f,allow_nan=False,separators=(',',':'))
if __name__=='__main__':run(int(sys.argv[1]))
