from .switch6 import *
def data():
    xy=np.load(CACHE/'teach6.npz')['x'].astype(float)
    rows=json.loads((HERE/'train6.json').read_bytes())
    l=np.array([-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61])
    x=xy[:,0,20,3]*132.06+xy[:,0,20,6:20]@l-6.41
    return xy,rows,x
def source(reg=.0005):
    xy,rows,_=data()
    a=xy[[g['20'][1] for k,g in rows],2,20:90]
    def emit(z):return json.dumps(np.array(z).round(7).tolist(),separators=(',',':')).replace('[','{').replace(']','}')
    scale=np.r_[[1.]*3,[.1]*3,[.12]*14,[3.]*14,[.18]*14]
    mu=a.mean(0)
    mats=[]
    for j in range(70):
        z=a[:,j]-mu[j]
        h=z[:,:48]
        mats.append(np.linalg.solve(h.T@h+reg*len(h)*np.diag(scale**2),h.T@z[:,48:]))
    return base()+f'static const double center6[][48]={emit(mu[:,:48])},ref6[][14]={emit(mu[:,48:])},gain6[][48][14]={emit(mats)};\n'+(HERE/'dist6.c').read_text()
def rank6(label):
    p,rows=read(label)
    old={tuple(k):g for k,g in verify('dev5')}
    for k,g in rows:
        a=old[tuple(k)]
        for n,r in [('stock','stock'),('parent','m1-1')]:assert g[n]['trajectory']==a[r]['trajectory']
        g['ONNX']=a['ONNX']
    result=[]
    for arm in rows[0][1]:
        v=[g[arm] for k,g in rows]
        result.append((sum(a['fall'] for a in v),-sum(effect(a) for a in v),arm,sum(g[arm]['fall'] and not g['parent']['fall'] for k,g in rows),sum(a['refused'] for a in v)))
    for z in sorted(result):
        if z in sorted(result)[:9] or z[2] in ('stock','parent','ONNX'):print(z,p['params'].get(z[2]))
    return sorted(result)
def controls():return {'stock':[0]*6,'parent':[0]*5+[-1]}
if __name__=='__main__':
    xy,rows,x=data()
    keys=[tuple(k) for i,(k,g) in enumerate(rows) if g['parent'][0] or (g['20'][0] and i%3==0) or i%25==0]
    cfg=controls()
    for j in (26,37,58,80):
        for v in [.4,.7,1.]:
            for d in [.5,1.]:
                cfg[f'd{len(cfg)}']=[-100,100,j,v,d,1.]
    print(len(keys),flush=True)
    launch('local6',keys,cfg,source(),16,'unified')
