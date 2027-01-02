"""Compare learned postures to continuing the corrective step in matched branches."""
from .optimize import *
def learned(name):
    return np.array(json.loads((OUT/name/'end.json').read_bytes())['mu'])
def fixed(table):
    return """
static const double*protect_params(const double*k,int j){
    static const double rows[5][18]={"""+',\n'.join('{'+','.join(map(str,row))+'}' for row in table)+"""};
    return rows[j];
}
"""
def inspect(data,baseline):
    for j in range(data.shape[1]):
        v=data[:,j]
        z=baseline
        keep=(z[:,0]>0)&(v[:,0]>0)
        p=v[keep]
        print(j,'saved',int(((v[:,0]==0)&(z[:,0]>0)).sum()),'lost',int(((v[:,0]>0)&(z[:,0]==0)).sum()),
              'touch',int((v[:,4]>.2).sum()),'slide',int((v[:,3]>.05).sum()),
              'forces',np.round(np.percentile(p[:,[4,6,7]],[50,95],axis=0),1).tolist(),
              'mean',np.round(np.mean(p[:,[4,6,7]],axis=0),1).tolist(),
              'change',round(float(np.mean(cost(data)[:,j]-cost(data)[:,0])),2),flush=True)
def compare(name,options,names=['forecast'],workers=8,horizon=92,source=None):
    src=source or safety_src()
    folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'source.c').write_bytes(src.encode())
    rows=anchor_rows(names)
    common=FORECAST+[2.,2.]+[0.]*16
    jobs=[(c,t,[common]+[FORECAST+list(g[int(a[0])]) for g in options],common,horizon) for c,b,z,t,a in rows]
    (folder/'design.json').write_text(dump(dict(names=names,options=np.array(options).tolist(),common=common,
        source=sha(src.encode()),count=len(rows),horizon=horizon)))
    start=time.time();vals=[]
    with ProcessPoolExecutor(workers,initializer=init_fork,initargs=(src,)) as pool:
        for i,v in enumerate(pool.map(branch_run,jobs,chunksize=2)):
            vals.append(v)
            if i%500==499:print(name,i+1,round(time.time()-start),flush=True)
    x=np.asarray(vals)
    np.save(folder/'scores.npy',x)
    (folder/'end.json').write_text(dump(dict(elapsed=time.time()-start,episodes=len(rows)*(len(options)+1),sha256=sha(x.tobytes()))))
    inspect(x,x[:,0])
def offsets(table,delta):
    a=table.copy()
    a[:,0]=np.clip(a[:,0]+delta,.305,.71)
    a[:,1]=np.clip(a[:,1]+delta*.72,.21,.55)
    return a
if __name__=='__main__':
    v=learned('care1')
    print(v.round(2))
    compare('care_first',[offsets(v,d) for d in [0.,-.1,.08,.16]])


