from .region_test import *
from .risk import *
def src(tag='local1',risk='risk1'):
    return code(tag,render_risk(risk),'adaptive')
def start(src):
    global lab
    lab=Lab(False,walk=False,source=src)
    lab.dll.configure_r.argtypes=[ct.c_void_p];lab.dll.configure_r.restype=None
def collect(job):
    c,k=job
    cfg=np.zeros(64);cfg[:len(k)]=k
    lab.dll.configure_r(cfg.ctypes.data)
    data=lab.simulate(c,'test')
    r=score(c,data)
    y,z,aux,s,x,seg,off=data
    obs=np.zeros((len(y),51),'f')
    obs[:,:34]=y[:,16:50];obs[1:,34:48]=y[:-1,50:64];obs[:,48:51]=x[:,:3]
    t=c[3]
    valid=((y[:,15].astype(int)&16)==0)&(np.arange(len(y))>=t)&(np.arange(len(y))<off+90)
    return (r,obs[valid] if r['trigger'] else None)
def examples(tag='local1',name='fork1',count=4096,workers=4):
    chosen=high(count)
    folder=OUT/name;folder.mkdir(exist_ok=False)
    code=src(tag)
    opts=[[q,.115,.075,d,.39,1,h,w] for q,d,h,w in [(.2,42,0,.85),(2,42,0,.85),(3.5,30,.7,.85),(4.5,45,0,.92)]]
    (folder/'design.json').write_text(dump(dict(options=opts,n=count,tag=tag,sha=sha(code.encode()))))
    items=[(c,opts[i%len(opts)]) for i,(c,b) in enumerate(chosen)]
    frames=[];tot=np.zeros((len(opts),5),int)
    with ProcessPoolExecutor(workers,initializer=start,initargs=(code,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb',compresslevel=3) as f:
        for i,(r,w) in enumerate(pool.map(collect,items,chunksize=4)):
            c,b=chosen[i]
            f.write((dump([c,dict(base=b,test=r,cfg=items[i][1])])+'\n').encode())
            tot[i%len(opts)]+=[b['fall'],r['trigger']>0,b['fall'] and not r['fall'],not b['fall'] and r['fall'],r['success'] and b['fall']]
            if w is not None:frames.append(w)
            if i%1000==999:print(i+1,tot.tolist(),flush=True)
    x=np.vstack(frames);init_net();y=ask(x)
    np.savez(CACHE/(name+'_teacher.npz'),x=x,y=y)
    (folder/'end.json').write_text(dump(dict(episodes=len(chosen),queries=len(x),summary=tot.tolist(),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
    print(tot,len(x),flush=True)
if __name__=='__main__':
    examples()
    from .local import identify
    identify('local2',480,['bank','mentor','fork1'],.018,8)

