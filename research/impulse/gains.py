"""Ridge identification of an emergency feedback law, with gait coordinates from G37."""
from .queries import *
def fit(names,tag,cols,ridge,ratio=1.,delta=0.):
    lib=ct.CDLL(str(native.compile_text('impulse',parent())))
    lib.phase_batch_b.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p]
    n=len(cols)*52
    xx=np.zeros((n,n));xy=np.zeros((n,14));total=0
    logs=[]
    for name in names:
        data=np.load(CACHE/(name+'_teacher.npz'))
        x,y=data['x'],data['y']
        mask=(np.linalg.norm(x[:,3:5],axis=-1)<.53)&(np.linalg.norm(x[:,:2],axis=-1)<7)
        x=x[mask];y=y[mask]
        for i in range(0,len(y),4096):
            a=x[i:i+4096].astype('d',order='C')
            b=y[i:i+4096].astype('d')
            phase=np.empty((len(a),24))
            lib.phase_batch_b(a.ctypes.data,len(a),phase.ctypes.data)
            q=np.c_[np.ones(len(a)),a]
            d=(q[:,None,:]*phase[:,cols,None]).reshape(len(a),-1)
            target=b+delta*(a[:,34:48]+np.clip(b-a[:,34:48],-.39,.39)-b)
            weight=ratio if name=='bank' else 1.
            if i%40960==0:logs.append((d[:256],b[:256]))
            else:
                xx+=weight*(d.T@d);xy+=weight*(d.T@target);total+=weight*len(a)
        print(name,len(a),len(y),total,flush=True)
    w=np.linalg.solve(xx+np.diag(np.maximum(xx.diagonal(),total*.0025)*ridge),xy)
    x,y=map(np.vstack,zip(*logs))
    loss=np.sqrt(((x@w-y)**2).mean(0))
    print('unseen frames',np.round(loss,3),flush=True)
    folder=OUT/tag;folder.mkdir(exist_ok=False)
    w=np.round(w,8)
    np.save(folder/'gains.npy',w)
    (folder/'fit.json').write_text(dump(dict(names=names,cols=cols,ridge=ridge,ratio=ratio,delta=delta,
            loss=loss.tolist(),weighted_train=total,sha=sha(w.tobytes()))))
def render(tag):
    folder=OUT/tag
    meta=json.loads((folder/'fit.json').read_bytes())
    w=np.load(folder/'gains.npy')
    assert sha(w.tobytes())==meta['sha']
    cols=meta['cols']
    body=',\n'.join(','.join(format(v,'.8f') for v in row) for row in w)
    return f"""
static void emergency(const double *o,double *v){{
    static const int col[]={{{','.join(map(str,cols))}}};
    static const double gains[]={{{body}}};
    const double *g=gains;
    double phase[24];
    phase_b(o,phase);
    for(int j=0;j<14;j++)v[j]=0.;
    for(int k=0;k<{len(cols)};k++){{
        double p=phase[col[k]];
        for(int i=0;i<52;i++){{
            double h=i?p*o[i-1]:p;
            for(int j=0;j<14;j++)v[j]+=h*(*g++);
        }}
    }}
}}
"""
if __name__=='__main__':
    fit(['mentor','bank'],'reg1',[0,1,2,3,6,7,10,11,18,19,20,21],.002,.44)
    fit(['mentor','bank'],'reg2',list(range(24)),.0005,.44)

