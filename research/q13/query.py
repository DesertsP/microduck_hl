"""Query sitstand on visited states. Persist only simulated state/action pairs."""
from . import arena as A
from .arena import *
REC="""
static double logq[300][62];
API const double* records(void){return &logq[0][0];}
API void reset_log(void){memset(logq,0,sizeof logq);}
"""
def init_query(ext='',variants=None):
    if not ext:ext="""static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
        return duck_action(p,s,o,u,flags,slot);
    }"""
    ext=ext.replace('static int student(','static int inner(')
    ext+=REC+"""
static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=inner(p,s,o,u,flags,slot);
    if(t>=0&&t<300&&!rc){
        memcpy(logq[t],o,48*sizeof(double));
        memcpy(logq[t]+48,u,14*sizeof(double));
    }
    return rc;
}
"""
    A.init(ext,variants or {'record':([0.],None)})
    A.obj.bridge.records.restype=ct.POINTER(ct.c_double)
    A.obj.bridge.reset_log.restype=None

def one(item):
    k,base,name=item
    A.obj.bridge.reset_log()
    v=A.run(k,name)
    if name=='record':assert base['joint']['hash']==v['hash']
    y=np.ctypeslib.as_array(A.obj.bridge.records(),(300,62)).copy()
    out=np.zeros((300,76),'f')
    out[:,:62]=y
    ob=np.zeros(61,'f')
    for t,z in enumerate(y):
        if not z[5]:break
        ob[:48]=z[:48];ob[48]=float(t<100)
        out[t,62:]=A.network(ob)
    return v,out
def launch_query(tag,parent,n=0,ext='',variants=None,workers=8):
    keys=read(parent)
    if n:keys=keys[:n]
    folder=TMP/tag;folder.mkdir(exist_ok=False)
    name=next(iter(variants)) if variants else 'record'
    a=np.lib.format.open_memmap(folder/'query.npy',mode='w+',dtype='f',shape=(len(keys),300,76))
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=init_query,initargs=(ext,variants)) as pool,gzip.open(folder/'stats.gz','xt') as f:
        for i,(v,o) in enumerate(pool.map(one,((k,g,name) for k,g in keys),chunksize=5)):
            a[i]=o
            f.write(json.dumps([keys[i][0],v])+'\n')
            if (i+1)%256==0:print(tag,i+1,time.time()-start,flush=True)
    a.flush()
    (folder/'end.json').write_text(json.dumps(dict(parent=parent,n=len(keys),name=name,sha=fingerprint(folder/'stats.gz'),observations=fingerprint(folder/'query.npy'))))
if __name__=='__main__':launch_query('query01','train02',workers=7)
