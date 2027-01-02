"""Is the switch a reaction confined to 100 ms? Enforce the original step envelope."""
from .forks import *
class Probe(Fork):
    def __init__(self,t=999,n=0,group='none',cap=0.,log=False):
        super().__init__(t,n,group,log)
        self.cap=cap;self.measures=[]
    def __call__(self,t,a,speed,prev_u,u,rc,h,m,d,c):
        out=super().__call__(t,a,speed,prev_u,u,rc,h,m,d,c)
        if self.start<=t<self.start+self.n and not rc and self.cap:
            q=r.p[int(r.p[int(r.p[5])]):]
            assert q[3]==.39 and q[5]==1.
            out=prev_u+np.clip(out-prev_u,-self.cap,self.cap)
            out=np.clip(out,np.array(c.low[:])-r.home+.02,np.array(c.high[:])-r.home-.02)
            out=out.astype('f').astype('d')
        if 55<=t<=145:
            self.measures.append(np.r_[t,d.geom_xpos[list(r.s.w.feet),:].ravel(),d.qvel[:6],out])
        return out
def one(case):
    cfg,j,t=case
    out=[]
    ref={}
    for arm in ['joint','q12','onnx']:
        f=Probe(log=True);v,y=simulate(cfg,j,arm,f)
        ref[arm]=(v,np.asarray(f.measures))
        if arm=='joint':base=y
    for cap in [.39,0.]:
        for group in ['all','pitch','legs']:
            for n in [5,10,15,20,30,45,65,200-t]:
                f=Probe(t,n,group,cap)
                a,y=simulate(cfg,j,'joint',f)
                assert np.array_equal(base[:167+t],y[:167+t])
                m=np.stack(f.measures)
                out.append(dict(cfg=cfg,j=j,start=t,n=n,group=group,cap=cap,fall=a['first45'],done=a['stable'],
                   jump=round(float(abs(np.diff(m[:,13:],axis=0)).max()),4),clip=a['clip'],fault=a['fault']))
    return case,ref,out
if __name__=='__main__':
    dst=TMP/'support01';dst.mkdir(exist_ok=False)
    cases=[(cfg,j,t) for cfg in ['new','stock'] for j in [-.24,.24] for t in [60,65,68,70,72,74,75,76,78]]
    with ProcessPoolExecutor(5,initializer=H.init) as pool,gzip.open(dst/'rows.gz','xt') as f:
        for (cfg,j,t),ref,z in pool.map(one,cases):
            if t==60:
                key=f'{cfg}_{j}'
                np.savez_compressed(dst/(key+'.npz'),**{n:v[1] for n,v in ref.items()})
                (dst/(key+'.json')).write_text(json.dumps({n:v[0] for n,v in ref.items()}))
            for x in z:f.write(json.dumps(x)+'\n')
    print('done',len(cases))
