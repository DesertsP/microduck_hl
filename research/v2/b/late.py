"""Diagnostic before the first observed 10° on unrescued development falls.
No marker from this analysis is available to the controller.
"""
from .tracking import *
from .fit import schedule
from collections import Counter,defaultdict
def samples(tag):
    cfg,src,rr=rows_of(tag)
    seen={key(r) for r in rr if r['trigger']>0}
    if cfg.get('pressure'):
        mm=np.memmap(OUT.parent/cfg['baseline']/'obs.bin',dtype='<f4',mode='r').reshape(-1,75)
        def sensors(a):
            m=mm[a['offset']:a['offset']+a['calls']]
            assert digest(m.tobytes())==a['obs_sha']
            return m[:,:51]
    else:
        rr,O,_=load(cfg['baseline'])
        ids={key(r):i for i,r in enumerate(rr)}
        def sensors(a):return O[ids[key(a)]]
    for k,a in src.items():
        if k in seen or not a['fall'] or a['first10'] is None:continue
        t=a['task']
        if not t.startswith(('turn','short')):continue
        n=a['first10']
        end=310 if t.startswith('turn') else 250
        if n<end or a['drops']:continue
        h=sensors(a)
        if len(h)<=n:continue
        yield k,h[n-14:n+1].astype(float),n-end
def run(name):
    cfg=json.loads((HERE/'evidence'/(name+'.json')).read_bytes())
    rows=[row for l in cfg['cohorts'] for row in samples(l)]
    n=len(rows)
    keys,O,offset=zip(*rows)
    o=np.array(O)
    phase=schedule(o.reshape(-1,51)).reshape(n,15,24)
    angle=np.hypot(o[:,:,3],o[:,:,4])
    out={}
    for kind in ['short','turn']:
        mask=np.array([k[1].startswith(kind) for k in keys])
        for lower,upper in [(0,12),(12,25),(25,36),(36,100)]:
            ok=mask&(np.array(offset)>=lower)&(np.array(offset)<upper)
            def value(a):
                return [float(v) for v in np.percentile(a[ok],[10,50,90]).round(4)]
            p=o[:,:,3];r=o[:,:,4]
            main=np.abs(p[:,-1])>np.abs(r[:,-1])
            g=out[f'{kind}{lower}']=dict(n=int(ok.sum()),
                mat=sum(k[2]=='mat' for k,a in zip(keys,ok) if a),
                pitch_pos=int((ok&main&(p[:,-1]>0)).sum()),pitch_neg=int((ok&main&(p[:,-1]<0)).sum()),
                roll=int((ok&~main).sum()),feet=value(abs(phase[:,-6,1])),wz=value(abs(o[:,-6,2])),
                pitch=value(p[:,-6]),angle=value(angle[:,-6]),roll_power=value(abs(r[:,-6])),
                v=value(np.linalg.norm(o[:,-6,20+IND],axis=1)))
            print(kind,lower,g)
    create(HERE/'evidence'/(name+'-late.json'),(json.dumps(out,indent=1)+'\n').encode())
if __name__=='__main__':run(sys.argv[1])
