"""Run paired development ablations on the same prefixed machines."""
from .gains import *
def cfile(name):
    return (HERE/(name+'.c')).read_text(encoding='utf-8-sig')
def controller(tag,code='rescue',extra=''):
    return parent()+'\n'+render(tag)+extra+'\n'+cfile(code)+"""
static double params_r[64];
API void configure_r(const double *k){memcpy(params_r,k,sizeof(params_r));}
API int candidate(const double*p,double*s,const double*o,double*u){
    return save_r(p,s,o,u,params_r);
}
"""
def init_lab(src):
    global scene
    scene=Lab(False,walk=False,source=src)
    scene.dll.configure_r.argtypes=[ct.c_void_p];scene.dll.configure_r.restype=None
def simulate(job):
    c,k=job
    cfg=np.zeros(64);cfg[:len(k)]=k
    scene.dll.configure_r(cfg.ctypes.data)
    return score(c,scene.simulate(c,'test'))
def high(count=1152):
    rows=read('bank')
    rng=np.random.default_rng(1071)
    return [rows[i] for i in rng.permutation(len(rows)) if rows[i][0][-1] and rows[i][1]['tilt']>9][:count]
def tests(name,src,chosen,configs,workers=5):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'design.json').write_text(dump(dict(configs=configs,count=len(chosen),source=sha(src.encode()))))
    (folder/'source.c').write_bytes(src.encode())
    start_time=time.time()
    result=[]
    with ProcessPoolExecutor(workers,initializer=init_lab,initargs=(src,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=2) as f:
        for v in configs:
            trials=list(pool.map(simulate,[(c,v) for c,b in chosen],chunksize=5))
            counts=np.zeros(9,int);contact=[]
            for (c,b),z in zip(chosen,trials):
                f.write((dump([c,dict(base=b,test=z,cfg=v)])+'\n').encode())
                counts+=[b['fall'],z['trigger']>0,b['fall'] and not z['fall'],z['fall'] and not b['fall'],b['fall'] and z['success'],b['success'] and not z['success'],
                    z['protect']>0, bool(set(z['hard'])-set(b['hard'])),z['first_head']>=0]
                if b['fall'] and z['fall']:contact.append(np.subtract(z['peaks'],b['peaks']))
            delta=np.round(np.mean(contact,axis=0),2).tolist() if contact else []
            print(name,v,counts,delta,round(time.time()-start_time),flush=True)
            result.append(dict(cfg=v,counts=counts.tolist(),delta=delta))
    (folder/'end.json').write_text(dump(dict(episodes=len(chosen)*len(configs),summary=result,sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
if __name__=='__main__':
    chosen=high()
    for tag in ['reg1','reg2']:
        tests('probe_'+tag,controller(tag),chosen,[[q,.05,q*.42,42,.39,1,h,w] for q,h,w in [
           (.25,0,1),(.18,0,1),(.25,1,1),(.25,0,.75),(.25,0,1.2),(.35,0,1)]],4)

