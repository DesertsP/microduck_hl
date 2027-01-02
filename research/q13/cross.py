"""Freeze-only predictions. Do not use cross scores to select individual plants."""
from .fit_down import *
def metrics(i,y,fault):
    t=150+N.wait
    g=y[t:];end=[91,59][i];ref=r.real[r.T:r.T+end]
    def pitch(y):return np.degrees(np.arctan2(y[:,14],-y[:,16]))
    def rms(y):return round(float(np.sqrt(np.mean(y*y))),4)
    def first(mask):
        a=np.flatnonzero(mask)
        return int(a[0]-t) if len(a) else None
    tilt=np.degrees(np.arctan2(np.linalg.norm(y[:,14:16],axis=1),-y[:,16]))
    return dict(fault=fault,fall=first(tilt>=45.),back=first(pitch(y)<=-45.),early=first((np.arange(len(y))>=t)&(pitch(y)<-8.)),
        angle=rms(pitch(g[:end])-pitch(ref)),gyro=rms(g[:end,18]-ref[:,18]),q=rms(np.degrees(g[:end,:14]-ref[:,:14])),
        pitch=pitch(g[:100:5]).round(3).tolist(),tail=round(float(tilt[-25:].max()),3))
def predict(job):
    i,id,pars,mode=job
    out={}
    for actor in actors:
        y,f=run(i,pars,actor,300,mode)
        out[actor]=metrics(i,y,f)
    return [i,id,mode],out
def prepare(new):
    global actors
    init()
    actors=['q12','joint','onnx']
    if new:
        from . import delivery as D
        D.bind()
        actors.append('student')
def launch(tag,n,release=False):
    folder=TMP/tag;folder.mkdir(exist_ok=False)
    path=TMP/'descent01/lock.json'
    params=json.loads(path.read_text())
    (folder/'plan.json').write_text(json.dumps(dict(lock=fingerprint(path),onnx=MODEL,parent=sha(source()),release=release)))
    jobs=[(i,k,p,mode) for k,p in enumerate(params) for i in [0,1] for mode in ['diff','native','zero']]
    with ProcessPoolExecutor(n,initializer=prepare,initargs=(release,)) as pool,gzip.open(folder/'rows.gz','xt') as f:
        for row in pool.map(predict,jobs):f.write(json.dumps(row)+'\n')
    (folder/'end.json').write_text(json.dumps(dict(n=len(jobs),sha=fingerprint(folder/'rows.gz'))))
if __name__=='__main__':launch(sys.argv[1],int(sys.argv[2]),len(sys.argv)>3)
