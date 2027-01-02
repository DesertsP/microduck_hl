"""RL phases and affine early residuals on fixed, independently selected demonstrations."""
from .transfer import *
from .fusion import fused
def stages():
    d=np.load(CACHE/'matched.npz')
    groups=json.loads((REVIEW/'index.json').read_bytes())
    frames=dict(zip(d['ids'],d['frames']))
    summary={}
    for tag in ['strict','balance','negative']:
        ids=[z['id'] for z in groups if z['tag']==tag]
        a=np.stack([frames[j][[0,2]] for j in ids])
        table=[]
        for i,j in [(5,10),(10,20),(20,50)]:
            z=a[:,:,i:j]
            diff=(z[:,:,:,71:75]-a[:,:,i-1:i,71:75]).reshape(len(a),2,j-i,2,2)
            def med(x):return np.round(np.median(x,axis=0),4).tolist()
            table.append(dict(gyro=med(np.linalg.norm(z[:,:,:,:2],axis=-1).max(2)),
              foot_mm=med(np.linalg.norm(diff,axis=-1).max((2,3))*1000),
              tilt=med(np.linalg.norm(z[:,:,:,3:5],axis=-1).max(2)),
              hip=med(abs(z[:,:,:,50]+z[:,:,:,59]).max(2)),knee=med(abs(z[:,:,:,51]+z[:,:,:,60]).max(2)),
              ankle=med(abs(z[:,:,:,52]+z[:,:,:,61]).max(2))))
        summary[tag]=dict(n=len(a),stages=table)
        print(tag,[(u['gyro'],u['foot_mm']) for u in table])
    return summary
def fit():
    dst=OUT/'early';dst.mkdir(exist_ok=False)
    (dst/'stages.json').write_text(dump(stages()))
    f=np.load(REVIEW/'rescue.npz',allow_pickle=False)
    x=[f['obs'][:,4:19,:51].reshape(-1,51)]
    wt=[np.repeat(np.where(f['tag']=='strict',3.,1.),15)]
    advice=np.load(CACHE/'advice.npy',mmap_mode='r')
    rows=read('advice')
    for j,w in enumerate(advice):
        w=w[:,4:19]
        ok=np.array([not r[2]['fall'] for r in rows[j*len(w):(j+1)*len(w)]])
        active=((w[:,:,78].astype(int)&16)==0)&(w[:,:,5]<-.86)
        x.append(w[active,:51]);wt.append(np.broadcast_to(np.where(ok,3.,.15)[:,None],active.shape)[active])
    x=np.vstack(x).astype('d');wt=np.concatenate(wt)
    init_net();y=ask(x)
    lib=ct.CDLL(str(native.compile_text('sample',fused()+"""
API void compare_r(const double*x,int n,double*y,double*z){
    for(int i=0;i<n;i++,x+=51,y+=14,z+=24){emergency(x,y);phase_b(x,z);}
}
""")))
    lib.compare_r.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p]
    lib.compare_r.restype=None
    base=np.empty(y.shape);z=np.empty((len(x),24))
    lib.compare_r(x.ctypes.data,len(x),base.ctypes.data,z.ctypes.data)
    cols=[0,1,2,6,8,10,11,12,13,18]
    q=np.c_[np.ones(len(x)),x]
    a=(q[:,None,:]*z[:,cols,None]).reshape(len(x),-1)
    gram=(a.T*wt)@a
    w=np.linalg.solve(gram+.02*np.diag(np.maximum(gram.diagonal(),len(x)*.005)),(a.T*wt)@(y-base))
    print(len(x),np.sqrt(np.mean((y-base)**2)),np.sqrt(np.mean((y-base-a@w)**2)))
    np.save(dst/'gains.npy',w)
    (dst/'fit.json').write_text(dump(dict(cols=cols,sha=sha(w.tobytes()),n=len(x))))
if __name__=='__main__':fit()

