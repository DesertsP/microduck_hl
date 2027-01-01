"""Predict loss of balance on G37 from causal motor and inertial history."""
from .experiments import *
BATCH="""
API void risks(const float *obs,int n,float *out){
    for(int i=0;i<n;i++){
        double a[40]={0.};
        for(int t=0;t<101;t++,obs+=80,out+=80){
            double x[80],o[51];
            for(int j=0;j<51;j++)o[j]=obs[j];
            history_r(o,a,x);
            for(int j=0;j<80;j++)out[j]=x[j];
        }
    }
}
"""
def matrix(name):
    rows,w=load(name)
    lib=ct.CDLL(str(native.compile_text('danger',parent()+'\n'+cfile('danger')+BATCH)))
    lib.risks.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p]
    lib.risks.restype=None
    features=[];indices=[]
    for i in range(0,len(w),256):
        y=w[i:i+256]
        x=np.empty(y.shape,'f')
        lib.risks(y.ctypes.data,len(y),x.ctypes.data)
        keep=(x[:,:,0]>.55)&(np.linalg.norm(y[:,:,3:5],axis=2)>.055)&((y[:,:,78].astype(int)&16)==0)
        keep[:,:8]=False
        indices.append(np.argwhere(keep)+[i,0]);features.append(x[keep])
    ix=np.vstack(indices);x=np.vstack(features)
    fall=np.array([z['fall'] for c,z in rows])
    times=np.array([z['at']-c[3]+12 if z['at']>=0 else 1000 for c,z in rows])
    eta=times[ix[:,0]]-ix[:,1]
    np.savez(CACHE/(name+'_signals.npz'),ix=ix,x=x,fall=fall,eta=eta)
    print(name,x.shape,flush=True)
def signals(name):
    p=CACHE/(name+'_signals.npz')
    if not p.exists():matrix(name)
    t=np.load(p)
    return t['ix'],t['x'],t['fall'],t['eta']
def terms(spec):
    return np.array(sorted({(min(i,j),max(i,j)) for i in spec for j in range(80)}),int)
def expand(x,terms):
    y=np.empty((len(x),81+len(terms)),'f')
    y[:,0]=1.;y[:,1:81]=x
    for k in range(0,len(x),2048):
        z=x[k:k+2048]
        y[k:k+2048,81:]=z[:,terms[:,0]]*z[:,terms[:,1]]
    return y
def fit(name,tag,spec=(1,2,3,5,9),ridge=.001,n=120000,horizon=16):
    ix,x,fall,eta=signals(name)
    rng=np.random.default_rng(515)
    train=(ix[:,0]%30<24)&((ix[:,1]<82)|(eta<15))&(x[:,0]<2.2)
    sel=np.flatnonzero(train)
    if len(sel)>n:sel=rng.choice(sel,n,replace=False)
    interactions=terms(spec)
    a=expand(x[sel],interactions)
    label=(eta[sel]<=horizon).astype('f')
    h=np.zeros(a.shape[1],'f')
    reg=np.maximum((a*a).mean(axis=0),.01)*ridge*len(a)
    reg[0]=1.e-4
    for _ in range(10):
        q=1/(1+np.exp(-np.clip(a@h,-30,30)))
        w=q*(1-q)
        grad=a.T@(label-q)-reg*h
        step=np.linalg.solve((a.T*w)@a+np.diag(reg),grad)
        h+=step
        if np.max(abs(step))<1.e-4:break
    dst=OUT/tag;dst.mkdir(exist_ok=False)
    np.savez(dst/'risk.npz',coef=h,terms=interactions)
    (dst/'design.json').write_text(dump(dict(train=name,spec=spec,ridge=ridge,n=len(a),horizon=horizon)))
    check(name,tag,True)
def estimate(x,tag):
    f=np.load(OUT/tag/'risk.npz')
    w,inter=f['coef'],f['terms']
    return np.concatenate([expand(x[i:i+8192],inter)@w for i in range(0,len(x),8192)])
def check(name,tag,valid=False):
    ix,x,fall,eta=signals(name)
    q=estimate(x,tag)
    test=(np.arange(len(fall))%30>=24) if valid else np.ones(len(fall),bool)
    print(name,tag,'safe max',np.round(np.percentile(q[(~fall&test)[ix[:,0]]],[95,99,99.9,100]),3))
    for cut in [0.,2.,3.,4.,5.,6.,7.,8.,9.]:
        k=(q>cut)&test[ix[:,0]]
        if not k.any():continue
        _,id=np.unique(ix[k,0],return_index=True)
        j=np.flatnonzero(k)[id]
        yes=fall[ix[j,0]]
        print(cut,int(yes.sum()),int((~yes).sum()),np.round(np.percentile(x[j[yes],0]*.2,[10,50,90]),3),np.median(eta[j[yes]]))
def render_risk(tag):
    f=np.load(OUT/tag/'risk.npz')
    w,inter=f['coef'],f['terms']
    return cfile('danger')+"""
static double margin_r(const double*x){
    static const double coef[]={"""+','.join(map(str,w))+"""};
    static const unsigned char idx[]={"""+','.join(map(str,inter.ravel()))+"""};
    double p=coef[0];
    for(int j=0;j<80;j++)p+=coef[1+j]*x[j];
    for(int j=0;j<sizeof(idx)/2;j++)p+=coef[81+j]*x[idx[j*2]]*x[idx[j*2+1]];
    return p;
}
"""
if __name__=='__main__':fit('bank','risk1',ridge=.00015)

