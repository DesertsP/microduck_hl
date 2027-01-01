"""Run reference feedback from parent states, saving new offline queries."""
from .queries import *
def source():return parent()+'\n'+(HERE/'probe.c').read_text(encoding='utf-8-sig')
def start(src):
    global scene
    scene=Lab(True,walk=False,source=src)
    scene.dll.setup.argtypes=[ct.c_void_p]*2
    scene.dll.setup.restype=None
def trial(job):
    case,v=job
    a=np.zeros(16);a[:len(v)]=v
    scene.dll.setup(scene.policies['export'],a.ctypes.data)
    data=scene.simulate(case,'test')
    r=score(case,data)
    y,z,aux,s,x,seg,off=data
    t=case[3]
    obs=np.zeros((len(y),51),'f')
    obs[:,:34]=y[:,16:50];obs[1:,34:48]=y[:-1,50:64];obs[:,48:51]=x[:,:3]
    mask=((y[:,15].astype(int)&16)==0)&(np.arange(len(y))>=t)&(np.arange(len(y))<off+70)
    return r,obs[mask]
def test(name,configs,count=1152,workers=8):
    rows,_=load('bank')
    rng=np.random.default_rng(1071)
    chosen=[rows[i] for i in rng.permutation(len(rows)) if rows[i][0][-1] and rows[i][1]['tilt']>9][:count]
    folder=OUT/name;folder.mkdir(exist_ok=False)
    src=source()
    (folder/'design.json').write_text(dump(dict(configs=configs,count=count,source=sha(src.encode()))))
    start_time=time.time();frames=[]
    with ProcessPoolExecutor(workers,initializer=start,initargs=(src,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for v in configs:
            trials=list(pool.map(trial,[(c,v) for c,b in chosen],chunksize=6))
            counts=np.zeros(6,int)
            for (c,b),(z,w) in zip(chosen,trials):
                f.write((dump([c,dict(base=b,test=z,cfg=v)])+'\n').encode())
                counts+=[b['fall'],z['trigger']>0,b['fall'] and not z['fall'],z['fall'] and not b['fall'],b['fall'] and z['success'],b['success'] and not z['success']]
                if z['trigger']:frames.append(w)
            print(v,counts,round(time.time()-start_time),flush=True)
    x=np.vstack(frames)
    init_net()
    y=ask(x)
    np.savez(CACHE/(name+'_teacher.npz'),x=x,y=y)
    (folder/'end.json').write_text(dump(dict(episodes=len(chosen)*len(configs),queries=len(x),sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))))
if __name__=='__main__':
    test('mentor',[[q,.05,q*.42,42,.39,v,h] for q,v,h in [
        (.35,0,1),(.25,0,1),(.18,0,1),(.35,1,0),(.25,1,0),(.18,1,0),(.25,0,0),(.25,1,1)]])

