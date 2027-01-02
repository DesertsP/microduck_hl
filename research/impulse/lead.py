from .tree import *
def create(name):
    ix,x,_,_=signals(name)
    rows,a=load(name)
    b=parent()+cfile('danger')+cfile('lead')+"""
API void add(const float*obs,int n,float*dst){
    for(int i=0;i<n;i++){
        double h[32]={0.},a[40]={0.};
        for(int j=0;j<101;j++,obs+=80,dst+=96){
            double o[51],x[80],y[176];
            for(int k=0;k<51;k++)o[k]=obs[k];
            history_r(o,a,x);
            project_r(o,x,h,y);
            for(int k=0;k<96;k++)dst[k]=y[k+80];
        }
    }
}
"""
    lib=ct.CDLL(str(native.compile_text('lead',b)))
    lib.add.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p];lib.add.restype=None
    f=CACHE/(name+'_lead.npy')
    d=np.lib.format.open_memmap(f,mode='w+',dtype='f',shape=(len(ix),96))
    for i in range(0,len(a),512):
        sel=a[i:i+512]
        z=np.empty((len(sel),101,96),'f')
        lib.add(sel.ctypes.data,len(sel),z.ctypes.data)
        l,r=ix[:,0].searchsorted([i,i+len(sel)])
        d[l:r]=z[ix[l:r,0]-i,ix[l:r,1]]
    d.flush()
def augment(name,ix,x):
    path=CACHE/(name+'_lead.npy')
    if not path.exists():create(name)
    m=np.load(path,mmap_mode='r')
    orig=signals(name)[0]
    id=np.searchsorted(orig[:,0]*101+orig[:,1],ix[:,0]*101+ix[:,1])
    assert np.array_equal(orig[id],ix)
    return np.hstack([x,m[id]])
def check_both(name):
    ix,x,fall,eta=signals(name)
    y=augment(name,ix,x)
    p=predict('lead',y)
    np.save(CACHE/(name+'_leader.npy'),p)
    v=np.load(CACHE/(name+'_votes.npz'))
    sel=np.arange(len(fall))%30>=24 if name=='margin' else np.ones(len(fall),bool)
    print(name,sel.sum())
    for f in [p,v['t'],.5*(v['t']+p)]:
        for q in [2.,2.5,3.,3.5,4.,4.5,5.]:
            chosen=(f>q)&sel[ix[:,0]]
            ids,first=np.unique(ix[chosen,0],return_index=True)
            print(q,(~fall[ids]).sum(),round(float(np.median(x[chosen][first,0]*.2)),3),np.median(eta[chosen][first]))
if __name__=='__main__':
    learn('margin','lead',n=700000,rounds=235,depth=6,augment=augment,horizon=24)
    check_both('margin')
    check_both('bank')

