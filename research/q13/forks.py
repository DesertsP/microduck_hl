"""Teacher switches are synthetic mechanism probes, never candidate scores."""
from . import handoff as H
from .handoff import p,L
from .arena import *
r=L.r
groups={'all':list(range(14)),'legs':[0,1,2,3,4,9,10,11,12,13],'hk':[2,3,11,12],'ankle':[4,13],
        'neck':[5,6,7,8],'pitch':[2,3,4,11,12,13],'hip':[2,11],'knee':[3,12],
        'noankle':[i for i in range(14) if i not in (4,13)],'none':[]}
class Fork:
    def __init__(self,start=999,n=0,group='none',log=False):
        self.start=start;self.n=n;self.axes=groups[group]
        self.raw=None;self.trace=[];self.log=log;self.jump=0;self.lim=0
    def __call__(self,t,a,speed,prev_u,u,rc,h,m,d,c):
        apply=self.start<=t<self.start+self.n and not rc
        if apply or self.log:
            prev=self.raw if apply and self.raw is not None else prev_u
            obs=np.r_[a[17:],a[14:17],a[:14]-r.home,speed,prev,np.zeros(13)].astype('f')
            obs[48]=float(t<0)
            raw=L.net(obs)
            filt=prev_u+np.r_[np.full(5,.7),np.full(4,.5),np.full(5,.7)]*(raw-prev_u)
            if apply:
                self.raw=u.copy()
                self.raw[self.axes]=raw[self.axes]
                u=u.copy();u[self.axes]=filt[self.axes].astype('f')
                self.jump=max(self.jump,float(abs(u-prev_u).max()))
                self.lim+=int(np.any(abs(np.clip(u+r.home,c.low[:],c.high[:])-u-r.home)>1e-7))
            if self.log:
                loads=np.zeros(3);feet=list(map(int,r.s.w.feet))
                for j,contact in enumerate(d.contact):
                    if 0 not in contact.geom:continue
                    gid=sum(contact.geom);f=np.zeros(6);r.mj.mj_contactForce(m,d,j,f)
                    loads[feet.index(gid) if gid in feet else 2]+=f[0]
                self.trace.append(np.r_[t,np.degrees(np.arctan2(a[14],-a[16])),a[18],d.qpos[:3],
                    d.subtree_com[1],loads,a[:14]-r.home,speed,u,np.clip(u+r.home,c.low[:],c.high[:])-r.home,
                    h[3900:3914] if L.actor=='onnx' else raw])
        return u
def simulate(cfg,j,actor,obs):
    return p.run(actor,r.pars[cfg],-166,push=(60,j),observer=obs)
def one(case):
    cfg,j=case
    init={};traces={}
    for name in ['joint','q12','onnx']:
        rec=Fork(log=True)
        v,y=simulate(cfg,j,name,rec)
        if name=='joint':base=y
        init[name]=v;traces[name]=np.asarray(rec.trace)
    out=[]
    if abs(j)==.24:
        for t in [55,60,62,64,66,68,70,72,74,75,76,78,80]:
            for n in [5,200-t]:
                for group in groups:
                    if group=='none':continue
                    f=Fork(t,n,group)
                    a,y=simulate(cfg,j,'joint',f)
                    assert np.array_equal(y[:167+t],base[:167+t])
                    out.append([t,n,group,a['first45'],a['stable'],a['fault'],f.lim,round(f.jump,5),a['pitch']])
    return case,init,traces,out
if __name__=='__main__':
    dst=TMP/'fork01';dst.mkdir(exist_ok=False)
    cases=[(cfg,j) for cfg in ['new','stock'] for j in [-.24,.24,0.]]
    with ProcessPoolExecutor(4,initializer=H.init) as pool:
        for (cfg,j),ref,tr,results in pool.map(one,cases):
            k=f'{cfg}_{j}'
            np.savez_compressed(dst/(k+'.npz'),**tr)
            (dst/(k+'.json')).write_text(json.dumps(dict(base=ref,results=results)))
            print(k,len(results),flush=True)
