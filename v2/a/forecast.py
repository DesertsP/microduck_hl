"""Regularized risk estimates in onboard coordinates, fitted only on A data."""
from .witness import *
from .balanced import coefficients
from .profile import gate_data
from .pressure import init_panel
import itertools

def selection(p,x,motion):
    # Coarse physical eligibility, before adapting to response history.
    good=(abs(x[:,2])<.126)&(p[:,6]<.17)
    if motion:
        return good&(p[:,0]>0)&(p[:,3]>.081)&(p[:,4]<-.02)&(x[:,0]>-.137)&(p[:,5]>-1.4)
    return good&(p[:,1]>0)&(p[:,2]<=45)&(x[:,0]>.035)&(x[:,0]<.15)&(abs(p[:,5])<1.3)

def design(group,motion,readings=events,keep=selection):
    x0=[];y0=[];w0=[]
    for ref in group:
        r,i,t,p,x=readings(ref)
        fixed=keep(p,x,motion)
        n=np.bincount(i[fixed],minlength=len(r))
        j=i[fixed];when=t[fixed]
        f,w,g,m=mask(r)
        end=np.array([v['ticks']-v['drops'] for v in r])
        first=np.array([v['first10'] if v['first10'] else 999999 for v in r])
        # Target near-term failure in enough time to act.
        horizon=end[j]-when
        y1=f[j]&(horizon>=15)&(horizon<=85)&(first[j]>=when-2)
        y2=f[j]&(horizon>=12)&(first[j]>=when-5)
        y3=np.array([v['kind'] in ('mat','deep','firm','patch','shear') for v in r])[j]
        y4=np.array([v['kind'] not in ('wood','slick') for v in r])[j]
        ww=(1.+1.*w[j]+.35*g[j])/(n[j]**.67)
        x0.append(x[fixed]);y0.append(np.column_stack((y1,y2,y3,y4)).astype(float));w0.append(ww)
    return map(np.concatenate,(x0,y0,w0))

def regression(group=("train","x01"),reg=.10,readings=events,keep=selection):
    out=[]
    for motion in (True,False):
        x,y,w=design(group,motion,readings,keep)
        mu=np.average(x,axis=0,weights=w)
        sd=np.sqrt(np.maximum(np.average((x-mu)**2,axis=0,weights=w),1e-10))
        z=np.column_stack(((x-mu)/sd,np.ones(len(x))))
        h=z.T*w
        b=np.linalg.solve(h@z+np.eye(z.shape[1])*reg*w.sum(),h@y)
        coef=b[:-1]/sd[:,None]
        bh=np.vstack((coef,b[-1]-mu@coef))
        out.append(bh.T)
    return np.array(out)

def evaluate(ref,reg):
    r,i,t,p,x=events(ref)
    f,w,g,m=mask(r)
    print(ref,'all/wood/full/fell/mat',len(r),(w&g).sum(),g.sum(),f.sum(),(f&m).sum())
    for j,b in enumerate(reg):
        valid=selection(p,x,j==0)
        if j==0:
            valid&=(p[:,3]>.09)&(p[:,4]<-.03)
        else:valid&=p[:,4]>.075
        score=x@b[:,:-1].T+b[:,-1]
        q=score[valid];ii=i[valid];tt=t[valid]
        if not len(q):continue
        for k in range(4):
            top=np.full(len(r),-10.)
            np.maximum.at(top,ii,q[:,k])
            def stat(b):
                v=top[b&(top>-9.)]
                return np.round(np.percentile(v,[10,50,95,100]),2).tolist() if v.size else '-'
            print(('drive','stop')[j],k,'wood',stat(w&g),'pass',stat(g),'mat',stat(m&f))

if __name__=="__main__":
    reg=regression()
    for ref in sys.argv[1:]:evaluate(ref,reg)

