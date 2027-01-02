"""Inspect pre-intervention state on development rows. No post-trigger
signals, outcomes, machine descriptors or hidden measurements enter C.
"""
import argparse,ctypes as ct,gzip,json
from .summary import rows_of
from .screen import OUT,load_dll,changes,key,digest,np
from .prepare import load
from pathlib import Path
HEADER="""API double snapshot_b(const double*o,int n,double*h,double*phase){
    double r;
    for(int i=0;i<n;i++)r=assess_b(o+i*51,h);
    phase_b(o+(n-1)*51,phase);
    return r;
}
"""
def sample(label,actor):
    cfg,src,rows=rows_of(label)
    prog=gzip.decompress((OUT/label/'program.c.gz').read_bytes()).decode()
    d=load_dll(prog+'\n'+HEADER)
    d.snapshot_b.argtypes=(ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p)
    d.snapshot_b.restype=ct.c_double
    if cfg.get('pressure'):
        mm=np.memmap(OUT.parent/cfg['baseline']/'obs.bin',dtype='<f4',mode='r').reshape(-1,75)
        def sensors(k):
            a=src[k];m=mm[a['offset']:a['offset']+a['calls']]
            assert digest(m.tobytes())==a['obs_sha']
            return m[:,:51]
    else:
        rr,O,_=load(cfg['baseline'])
        ids={key(r):i for i,r in enumerate(rr)}
        def sensors(k):return O[ids[k]]
    for r in rows:
        if r['actor']!=actor or r['first_trigger']<0:continue
        k=key(r);a=src[k];at=r['first_trigger']
        obs=np.ascontiguousarray(sensors(k)[:at+1],dtype=float)
        h=np.zeros(296);phase=np.zeros(24)
        score=d.snapshot_b(obs.ctypes.data,len(obs),h.ctypes.data,phase.ctypes.data)
        o=obs[-1]
        tags=dict(group=label,s=a['seed'],kind=a['kind'],task=a['task'],at=at,**changes(a,r))
        tags.update(score=score,soft=h[104],floor=h[105],pitch=-o[3],roll=abs(o[4]),wx=abs(o[0]),wy=o[1],wz=abs(o[2]),
                    rollbar=h[52],short=-h[50],long=-h[80],vx=o[48],side=abs(phase[1]),mid=phase[3],dif=abs(phase[2]),
                    reach=phase[1]*phase[2],swing=phase[1]*phase[6],knee=abs(phase[6]),dist=abs(phase[8]),
                    rate=np.linalg.norm(o[:3]),lag=np.linalg.norm(np.delete(o[34:48]-o[6:20],[5,6,7,8])),
                    v=np.linalg.norm(np.delete(o[20:34],[5,6,7,8])),wmax=np.linalg.norm(obs[-8:,:3],axis=1).max(),
                    prior=np.hypot(obs[-32:,3],obs[-32:,4]).max())
        yield tags

def unpack(file):
    rows=json.loads((OUT/file).read_text())
    return {k:np.array([r[k] for r in rows]) for k in rows[0]}
if __name__=='__main__':
    import sys
    dest,actor,*groups=sys.argv[1:]
    units=[]
    for label in groups:
        units.extend(sample(label,actor))
        print(label,len(units),flush=True)
    with (OUT/dest).open('x') as f:json.dump(units,f)

