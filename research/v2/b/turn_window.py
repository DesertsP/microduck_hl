"""Describe missed turn losses on disclosed q09 development groups only."""
from .late import *
def evaluate(tag):
    cfg,src,rr=rows_of(tag)
    hit={key(r) for r in rr if r['trigger']>0}
    if cfg.get('pressure'):
        mm=np.memmap(OUT.parent/cfg['baseline']/'obs.bin',dtype='<f4',mode='r').reshape(-1,75)
        def sensors(a):
            m=mm[a['offset']:a['offset']+a['calls']]
            assert digest(m.tobytes())==a['obs_sha']
            return m[:,:51]
    else:
        rr,O,_=load(cfg['baseline']);ids={key(r):i for i,r in enumerate(rr)}
        def sensors(a):return O[ids[key(a)]]
    for k,a in src.items():
        if k in hit or not a['fall'] or not a['task'].startswith('turn') or a['first10'] is None or a['drops']:continue
        n=a['first10']
        if n>=310 or n<64:continue
        h=sensors(a)
        if n>=len(h):continue
        yield k,h[n-14:n+1].astype(float),n

def main():
    cfg=json.loads((HERE/'evidence'/'b50-development.json').read_bytes())
    rows=[r for g in cfg['cohorts'] for r in evaluate(g)]
    keys,o,t=zip(*rows);o=np.array(o);t=np.array(t)
    s=np.sign(o[:,-1,50])
    a=o[:,:,3]
    b=o[:,:,4]*s[:,None]
    out={}
    for lo,hi in [(64,100),(100,175),(175,310)]:
        m=(t>=lo)&(t<hi)
        if not np.any(m):continue
        def pct(x):return [float(v) for v in np.percentile(x[m],[10,50,90]).round(4)]
        pitch=np.abs(a[:,-1])>=np.abs(b[:,-1])
        q=dict(n=int(m.sum()),mat=sum(k[2]=='mat' for k,v in zip(keys,m) if v),
               pos=int((m&pitch&(a[:,-1]>0)).sum()),neg=int((m&pitch&(a[:,-1]<0)).sum()),
               rollp=int((m&~pitch&(b[:,-1]>0)).sum()),rolln=int((m&~pitch&(b[:,-1]<0)).sum()))
        for j in [-11,-6,-1]:
            q[str(j+1)]=dict(p=pct(a[:,j]),r=pct(b[:,j]),wx=pct(o[:,j,0]*s),wy=pct(o[:,j,1]),wz=pct(o[:,j,2]*s))
        print(lo,q)
        out[lo]=q
    create(HERE/'evidence/b50-development-turn.json',(json.dumps(out,indent=1)+'\n').encode())
if __name__=='__main__':main()
