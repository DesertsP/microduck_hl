"""Post-test attribution. No change to trajectory owner or primary scores."""
from .arena import *
from . import tail as W,activation as V,panel as D,arena as A,delivery as E
def keys():
    for seed in [12900239,*range(13120000,13120128)]:
        waits=[16,39,77,100,105,108,109,110,112,115,125] if seed==12900239 else [16,109]
        for wait in waits:
            for prior in [False,True]:
                for lag,imu in ([(3,0),(3,1),(6,0),(6,1)] if seed==12900239 else [(3,0),(6,1)]):
                    yield (seed,wait,prior,'base','wood',0,False,lag,imu)
def init():
    global stored
    with patch.object(W.J,'EXT',V.observe+W.J.EXT.replace('return tested_action(p,s,o,u,flags,slot);',V.body)):
        W.setup()
    A.obj.bridge.capture_info.restype=ct.POINTER(ct.c_double)
    A.obj.bridge.clear_capture.restype=None
    sim=A.obj.seat.sim
    reset=sim.reset
    def latency(*args,**kwargs):
        c=reset(*args,**kwargs)
        c.lag,c.imu_lag=timing
        return c
    sim.reset=latency
    raw=A.raw
    def record(*args):
        global stored
        stored=raw(*args)
        return stored
    A.raw=record
def one(key):
    global timing
    timing=key[-2:]
    W.hashes=[]
    A.obj.bridge.clear_capture()
    _,g=D.one((key[:7],BASES+['teacher_joint','student']))
    assert all(z['lag']==timing[0]*5 and z['imu']==timing[1]*20 for z in g.values())
    z=np.ctypeslib.as_array(A.obj.bridge.capture_info(),(10,)).copy()
    begin=150+key[1]+230*key[2]
    y=stored[begin:]
    q=y[:,3:7]
    a=np.degrees(np.arccos(np.clip(1-2*(q[:,1]**2+q[:,2]**2),-1,1)))
    g['student'].update(onset=int(z[0]-1),grace=int(z[6]),quiet=bool(z[7]),prefix300=W.hashes[-1],
        tilt=[round(float(a[i]),3) for i in [199,225,250,275,299,325,350,375,385,399,475]])
    return key,g
def run(tag,n):
    d=TMP/tag;d.mkdir(exist_ok=False)
    rows=list(keys())
    (d/'plan.json').write_text(json.dumps(dict(source=sha(E.payload()),keys=rows,model=MODEL,scale=1,
      filter=[.5,.7],hz=50,driver=fingerprint(__file__),extra=W.EXTRA)))
    a=next(g for k,g in read('tail01') if k==list((12900239,109,True,'base','wood',0,False)))
    with ProcessPoolExecutor(n,initializer=init) as pool,gzip.open(d/'stats.gz','xt') as f:
        for i,(k,g) in enumerate(pool.map(one,rows,chunksize=2),1):
            if k[:3]==(12900239,109,True) and k[-2:]==(6,1):
                assert all(g[n]['hash']==a[n]['hash'] for n in g)
            f.write(json.dumps([k,g],allow_nan=False)+'\n')
            if i%200==0:print(i,flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]))
