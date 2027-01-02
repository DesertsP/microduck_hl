"""Frozen diagnostic. A paired timing intervention on new wood proxies only.
This panel is not pooled into the primary independent evaluation.
"""
from .arena import *
from . import final as J,arena as A,delivery as E,panel as D
def design_keys():
    for seed in range(13100000,13100128):
        for wait in (16,39):
            for load in [0.,-.24,.24]:
                for lag in [3,6]:
                    for imu in [0,1]:
                        yield (seed,wait,False,'base','wood','q12',False,60,load,lag,imu)
def setup(profile):
    J.setup(profile,None)
    sim=A.obj.seat.sim
    reset=sim.reset
    def latency(*args,**kwargs):
        c=reset(*args,**kwargs)
        c.lag,c.imu_lag=timing
        return c
    sim.reset=latency
def trial(k):
    global timing
    timing=k[-2:]
    _,g=J.measured((k[:-2],BASES+['teacher_joint','student']))
    assert all(a['lag']==timing[0]*5 and a['imu']==timing[1]*20 for a in g.values())
    return k,g
def launch(profile,n):
    keys=list(design_keys())
    d=TMP/('clock01'+profile)
    d.mkdir(exist_ok=False)
    engine=D.fir_engine() if profile=='fir' else D.lab.source()
    info=dict(keys=keys,engine=sha(engine),payload=sha(E.payload()),model=MODEL,hz=50,scale=1,filter=[.5,.7],
        source=fingerprint(__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (d/'plan.json').write_text(json.dumps(info))
    with ProcessPoolExecutor(n,initializer=setup,initargs=(profile,)) as pool,gzip.open(d/'stats.gz','xt',compresslevel=3) as f:
        for i,row in enumerate(pool.map(trial,keys,chunksize=2),1):
            f.write(json.dumps(row,allow_nan=False)+'\n')
            if i%500==0:print(profile,i,flush=True)
    assert i==len(keys)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':
    if sys.argv[1]=='smoke':
        setup('original')
        for k in list(design_keys())[:12]:trial((12170000,)+k[1:])
        print('timing inputs verified')
    else:
        for p in ('original','fir'):launch(p,int(sys.argv[1]))
