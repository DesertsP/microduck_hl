"""Post-test check of two-second scoring on the exact latewood prefixes."""
from .arena import *
from . import latewood as L,tail as W,arena as A,delivery as E

def setup():
    # Preserve the observer; use the primary duration and original inputs.
    with patch.object(W,'setup',lambda:W.J.setup('original',None)):
        L.init()
    def record(fn):
        def call(*args):
            y=fn(*args)
            q=y[-100:,3:7]
            a=np.degrees(np.arccos(np.clip(1-2*(q[:,1]**2+q[:,2]**2),-1,1)))
            peaks.append([round(float(v),4) for v in (a[0],a.max(),a[-25:].max(),a[-1])])
            return y
        return call
    A.raw=record(A.raw)
    A.session=record(A.session)

def trial(job):
    global peaks
    k,h=job
    peaks=[]
    L.timing=k[-2:]
    W.hashes=[]
    A.obj.bridge.clear_capture()
    _,g=L.D.one((k[:7],BASES+['teacher_joint','student']))
    assert g['student']['hash']==h and len(peaks)==5,k
    for v,p in zip(g.values(),peaks):
        assert v['lag']==5*k[-2] and v['imu']==20*k[-1]
        v['tilt']=p
    return k,g

def run(n):
    jobs=[(k,g['student']['prefix300']) for k,g in read('latewood01') if k[0]!=12900239]
    assert len(jobs)==1024
    if not n:
        setup()
        for job in jobs[:8]:trial(job)
        print('prefix smoke OK')
        return
    d=TMP/'handoff01';d.mkdir(exist_ok=False)
    (d/'plan.json').write_text(json.dumps(dict(keys=[k for k,h in jobs],model=MODEL,scale=1,filter=[.5,.7],
      hz=50,source=sha(E.payload()),parent=fingerprint(TMP/'latewood01/stats.gz'),script=fingerprint(__file__),
      tilt=['first','peak','last25_peak','last'])))
    with ProcessPoolExecutor(n,initializer=setup) as pool,gzip.open(d/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(trial,jobs,chunksize=2),1):
            f.write(json.dumps(row,allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(int(sys.argv[1]))
