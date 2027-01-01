"""A compact empirical veto for marginal interventions. No inference library."""
from .risk import *
def discretize(x):
    q=np.linspace(0,100,33)[1:-1]
    cuts=np.percentile(x[::5],q,axis=0).T.astype('f')
    bins=np.empty(x.T.shape,np.uint8)
    for j,c in enumerate(cuts):bins[j]=np.searchsorted(c,x[:,j])
    return cuts,bins
HIST="""
API void accumulate(const unsigned char *b,int n,const float *g,const float *w,
                     const int *id,int m,const int *features,int nf,double *out){
    for(int j=0;j<nf;j++,out+=64){
        const unsigned char *a=b+n*features[j];
        for(int i=0;i<m;i++){
            int k=id[i],t=a[k];
            out[t]+=g[k];out[t+32]+=w[k];
        }
    }
}
"""
def learn(name,tag,n=260000,rounds=112,depth=5,augment=None,horizon=22,reader=signals,split=True):
    ix,x,fall,eta=reader(name)
    # Every episode uses a whole set of impulses. Reserve every fifth machine.
    train=(ix[:,0]%30<24)&(x[:,0]<2.4)&((ix[:,1]<81)|(eta<15))
    if not split:train=np.ones(len(x),bool)
    rng=np.random.default_rng(97)
    ii=np.flatnonzero(train)
    sel=np.sort(rng.choice(ii,min(len(ii),n),replace=False))
    x=x[sel] if augment is None else augment(name,ix[sel],x[sel])
    y=(eta[sel]<=horizon).astype('f')
    cuts,bins=discretize(x)
    lib=ct.CDLL(str(native.compile_text('hist',parent()+'\n'+HIST)))
    ptr=ct.c_void_p
    lib.accumulate.argtypes=[ptr,ct.c_int,ptr,ptr,ptr,ct.c_int,ptr,ct.c_int,ptr]
    lib.accumulate.restype=None
    preds=np.zeros(len(y),'f')
    trees=[];start=time.time()
    def split(idx,loc,level):
        grad=g[idx].sum();mass=w[idx].sum()
        leaf=[-1,0.,float(np.clip(grad/(mass+1.5),-3.,3.)*.16)]
        if level==depth or mass<8:
            tree[loc]=leaf;return
        attr=rng.choice(x.shape[1],min(36,x.shape[1]//3),replace=False).astype('i')
        stats=np.zeros((len(attr),2,32))
        lib.accumulate(bins.ctypes.data,len(y),g.ctypes.data,w.ctypes.data,idx.ctypes.data,len(idx),attr.ctypes.data,len(attr),stats.ctypes.data)
        left=stats.cumsum(2)[:,:,:31]
        gs,ws=left[:,0],left[:,1]
        score=gs**2/(ws+1.5)+(grad-gs)**2/(mass-ws+1.5)-grad**2/(mass+1.5)
        score[(ws<3)|(mass-ws<3)]=-1
        j,k=divmod(int(score.argmax()),31)
        if score[j,k]<.15:tree[loc]=leaf;return
        a=attr[j]
        tree[loc]=[a,cuts[a,k],0]
        m=bins[a,idx]<=k
        split(idx[m],loc*2+1,level+1)
        split(idx[~m],loc*2+2,level+1)
    for r in range(rounds):
        p=1/(1+np.exp(-preds))
        g=y-p;w=p*(1-p)
        tree=np.zeros(((2<<depth)-1,3),'f')
        split(np.flatnonzero(rng.random(len(y))<.72).astype('i'),0,0)
        preds+=evaluate(x,tree,depth)
        trees.append(tree)
        if r%20==19:print(r+1,round(time.time()-start),round(float(np.mean(abs(g))),4),flush=True)
    dst=OUT/tag;dst.mkdir(exist_ok=False)
    np.save(dst/'veto.npy',np.array(trees))
    (dst/'design.json').write_text(dump(dict(train=name,n=len(y),rounds=rounds,depth=depth,horizon=horizon,features=x.shape[1],source=sha(HIST.encode()))))
def evaluate(x,tree,depth):
    loc=np.zeros(len(x),int)
    ii=np.arange(len(x))
    for d in range(depth):
        a=tree[loc,0].astype(int)
        loc=np.where(a<0,loc,2*loc+1+(x[ii,a]>tree[loc,1]))
    return tree[loc,2]
def render_tree(tag,func="veto_r"):
    trees=np.load(OUT/tag/'veto.npy')
    vals=',\n'.join('{'+str(int(a))+','+str(b)+','+str(c)+'}' for a,b,c in trees.reshape(-1,3))
    return f"""
static double {func}(const double*x){{
    static const struct {{int col;float split,value;}} rules[]={{{vals}}};
    double sum=0.;
    for(int j=0;j<{len(trees)};j++){{
        int off=j*{trees.shape[1]},i=0;
        while(rules[off+i].col>=0){{
            int col=rules[off+i].col;
            i=2*i+1+((float)x[col]>rules[off+i].split);
        }}
        sum+=rules[off+i].value;
    }}
    return sum;
}}
"""
def predict(tag,x):
    code=parent()+'\n#define FEATURES '+str(x.shape[1])+'\n'+render_tree(tag)+"""
API void vet(const float*x,int n,float*y){
    for(int i=0;i<n;i++,x+=FEATURES){
        double a[256];for(int j=0;j<FEATURES;j++)a[j]=x[j];
        y[i]=veto_r(a);
    }
}
"""
    lib=ct.CDLL(str(native.compile_text('vet',code)))
    lib.vet.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p]
    lib.vet.restype=None
    y=np.empty(len(x),'f')
    lib.vet(x.ctypes.data,len(x),y.ctypes.data)
    return y
if __name__=='__main__':
    learn('margin','trees')



