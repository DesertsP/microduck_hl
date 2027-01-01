"""Teacher-forced sensing, per-arm action memory. Diagnostic only, never future rollout."""
from . import natural as N,delivery as E
from .arena import *
def playback(i):
    N.use(i)
    r=N.r
    start=-150-N.wait;end=[91,59][i]
    out={}
    def first(d,tol):
        ix=np.flatnonzero(np.max(np.abs(d),axis=1)>tol)
        return int(ix[0]+start) if len(ix) else None
    allcmd={}
    for actor in BASES+['student']:
        N.L.select(actor)
        h=np.zeros(4096);u=np.zeros(14);states=[]
        active=None;refused=None
        for t in range(start,end):
            u,rc=N.L.act(h,t,r.real[r.T+t],r.x['w'][r.T+t],u)
            if rc:
                refused=t
                break
            if actor=='student' and active is None and h[1750]!=0.:
                active=t
                assert int(h[1750])==t+1
            states.append(u+r.home)
        rows=np.asarray(states)
        allcmd[actor]=rows
        error=rows-r.x['u'][r.T+start:r.T+start+len(rows)]
        if actor=='q12':assert abs(error).max()<1e-6
        out[actor]=dict(n=len(rows),observed_1deg=first(error,np.deg2rad(1)),refused=refused,
             corrected=active,peak_deg=float(np.degrees(abs(error).max())))
    p=allcmd['joint'];z=allcmd['student']
    n=min(len(p),len(z))
    diff=z[:n]-p[:n]
    onset=first(diff,1e-7)
    out['comparison']=dict(first=onset,first_degree=first(diff,np.deg2rad(1)),peak_deg=float(np.degrees(abs(diff).max())))
    return out
if __name__=='__main__':
    N.initialize()
    E.bind()
    v=[playback(i) for i in [0,1]]
    d=TMP/'observed01';d.mkdir(exist_ok=False)
    (d/'summary.json').write_text(json.dumps(dict(result=v,source=sha(E.payload()),model=MODEL,scale=1,
      hz=50,filter=[.5,.7],driver=fingerprint(__file__)),indent=1))
    for x in v:print(x['comparison'],x['student'])
