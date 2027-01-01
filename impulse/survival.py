"""Estimate whether the learned stepping intervention can still return upright."""
from .evaluate_care import *
from .tree import learn,predict
TAP="""
static float* recorder_r;
API void recorder(float*dest){recorder_r=dest;}
static void snapshot_r(double*s,const double*o,const double*x){
    int t=(int)s[3510]++;
    float*r=recorder_r+t*192;
    for(int j=0;j<176;j++)r[j]=x[j];
    for(int j=0;j<12;j++)r[176+j]=s[3300+j];
    r[188]=o[3]+.038*o[1];r[189]=o[4]-.038*o[0];
    r[190]=sqrt(r[188]*r[188]+r[189]*r[189]);
    r[191]=s[3312];
}
"""
def source():
    src=locked(model(),FORECAST)
    return src.replace('static int save_r(',TAP+'static int save_r(').replace('double m=observed?margin_r(x):-50.;','snapshot_r(s,o,features);double m=observed?margin_r(x):-50.;')
def boot(code):
    global scene
    scene=Lab(walk=False,source=code)
    scene.dll.recorder.argtypes=[ct.c_void_p];scene.dll.recorder.restype=None
def extract(row):
    c,b,z,t,a=row
    rec=np.zeros((350,192),'f')
    scene.dll.recorder(rec.ctypes.data)
    y=scene.simulate(c,'test')[0]
    assert sha(y.tobytes())==z['hash']
    idx=np.flatnonzero((rec[:,94]>.195)&(np.arange(350)>=t))
    return rec[idx],idx
def label(name,workers=8):
    rows=anchor_rows([name])
    with ProcessPoolExecutor(workers,initializer=boot,initargs=(source(),)) as pool:
        outcomes=list(pool.map(extract,rows,chunksize=3))
    x=np.vstack([v[0] for v in outcomes])
    ix=np.vstack([np.c_[np.full(len(k),i),k] for i,(v,k) in enumerate(outcomes)])
    fall=np.array([z['fall'] for c,b,z,t,a in rows])
    eta=np.array([z['at'] if z['fall'] else 9999 for c,b,z,t,a in rows])[ix[:,0]]-ix[:,1]
    print(name,x.shape,fall.sum(),(~fall).sum(),flush=True)
    np.savez(CACHE/(name+'_after.npz'),x=x,ix=ix,fall=fall,eta=eta)
def after(name):
    f=np.load(CACHE/(name+'_after.npz'))
    return f['ix'],f['x'],f['fall'],f['eta']
def preview(name):
    ix,x,fall,eta=after(name)
    p=predict('survival',x)
    for q in [-1.,0.,1.,2.,3.,4.,5.,6.,7.,8.]:
        ok=(p>q)&(x[:,190]>.32)
        ids,pos=np.unique(ix[ok,0],return_index=True)
        yes=fall[ids]
        print(q,sum(yes),sum(~yes),np.round(np.percentile(x[ok][pos[yes],94],[10,50,90]),3),np.median(eta[ok][pos[yes]]))
if __name__=='__main__':
    label('develop')
    learn('develop','survival',n=150000,rounds=72,depth=4,horizon=20,reader=after,split=False)
    label('forecast')
    preview('forecast')

