"""Offline common evaluator for balance3h. No board interfaces."""
from .joint import S,ROOT,HERE,source,lab_source,sha
from sit import bench as B, teacher as T
from sit.north import effect
import numpy as np, json, gzip, ctypes as ct, time, sys, hashlib, subprocess
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from pathlib import Path
from collections import Counter
TMP=ROOT/'local'/'balance3h'
MODEL='1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50'
BASES=['q12','joint','onnx']

def design(start,n):
    for i in range(n):
        for wait,prior,kind,a in [(16,0,'wood',0),(39,0,'wood','q12'),(109,1,'wood',0),
                (16,0,'mat',0),(39,1,'mat','q12'),(77,0,'patch',0)]:
            yield (start+i,wait,bool(prior),'base',kind,a,False)
        for wait,prior,stress,kind,a,low in [(16,0,'zero','wood','near',0),(39,0,'base','wood','grid',1),
                (16,1,'combo','wood',0,1),(109,1,'combo','mat',1,1),(39,0,'weak','mat','near',0),
                (16,1,'drop','patch','q12',1)]:
            yield (start+i,wait,bool(prior),stress,kind,a,bool(low))

def bridge(src,ext):
    host=B.h.bridge_source()
    bind=host[host.index('typedef int (*WalkStep'):host.index('static double gains[6]')]
    tail=host[host.index('API int replay('):].replace('if(!status && t>=100)status=assist(p,s,t,o,u);','')
    assert 'assist(' not in tail
    tail=tail.replace('status=duck_action(p,s,o,u,ACTION_READY,SITSTAND);','''status=arm==0?field_action(p,s,o,u,ACTION_READY,SITSTAND):
         arm==1?duck_action(p,s,o,u,ACTION_READY,SITSTAND):student(p,s,o,u,ACTION_READY,SITSTAND);''')
    return src+'\n'+bind+'''
static int arm;
static const double *params,*weights;
API void choose(int a,const double*k,const double*w){arm=a;params=k;weights=w;}
API void configure(const double*k){}
'''+(ext or '#define student duck_action')+'\n'+tail

def init(ext='',variants=None,net=True):
    global obj,raw,session,bank,network
    src=lab_source()
    def setup(*args):
        wrap=bridge(src,ext)
        with patch.object(B.h,'bridge_source',lambda:wrap):
            return B.h.Harness(src,S.LOCK['sources']['merged'][1])
    with patch.object(B,'setup',setup):
        B.init('',{'stock':[0]*6},'unified')
    obj=B.bench
    obj.bridge.choose.argtypes=[ct.c_int,ct.c_void_p,ct.c_void_p]
    obj.bridge.choose.restype=None
    obj.default=obj.dll.adaptive
    raw=obj.seat.sim.run
    if net:
        assert T.sm.audit('sitstand')['sha256']==MODEL
        with patch.object(B,'init',lambda *a:None):
            T.init('unified')
        session=obj.seat.sim.run
        network=T.model
    bank={}
    for name,(k,w) in (variants or {}).items():
        bank[name]=(np.ascontiguousarray(k,float),np.load(w,mmap_mode='r') if w else np.zeros(1))
        assert bank[name][1].dtype==np.float64 and bank[name][1].flags.c_contiguous

def run(k,name):
    obj.dll.adaptive=obj.default if name in ('q12','onnx') else obj.dll.candidate
    obj.seat.sim.run=session if name=='onnx' else raw
    if name in bank:
        par,w=bank[name]
        obj.bridge.choose(2,par.ctypes.data,w.ctypes.data)
    else:obj.bridge.choose(int(name=='joint'),None,None)
    v=B.work(k)[1]['stock']
    return dict(fall=v['fall'],done=effect(v),refused=v['refused'],hard=v['hard'],errors=v['errors'],
      audit=v['audit_hard'],tick=v['fall_tick'],pitch=v['fall_pitch'],reason=v['reason'],hash=v['trajectory'],
      prefix=v['prepare_hash'],jump=v['walk_jump'],resume=v['resumed'],lag=v['lag'],imu=v['imu'])

def collect(k):
    traces=[]
    def record(o):
        x=network(o)
        traces.append(np.r_[o[:49],x].astype('f'))
        return x
    with patch.object(T,'model',record):
        v=run(k,'onnx')
    assert len(traces)==300+k[1] or v['refused']
    a=np.zeros((300,63),'f')
    if len(traces)==300+k[1]:
        a[:100]=traces[:100];a[100:]=traces[-200:]
    return v,a

def batch(job):
    k,names,trace=job
    out={};obs=None
    for name in names:
        if name=='onnx' and trace:out[name],obs=collect(k)
        else:out[name]=run(k,name)
    if len(set(v['prefix'] for v in out.values()))>1:
        # Joint can modify pre-walk. Flag, never assume identical sit state.
        assert k[2] and len(set(v['prefix'] for n,v in out.items() if n not in ('q12','onnx')))==1
    return (k,out),obs

def fingerprint(x):return hashlib.sha256(Path(x).read_bytes()).hexdigest()
def launch(tag,keys,variants=None,ext='',workers=8,trace=False,base=BASES,folder=TMP):
    keys=list(keys);names=[*base,*(variants or {})]
    assert len(keys)==len(set(keys))
    dest=folder/tag;dest.mkdir(parents=True,exist_ok=False)
    plan=dict(names=names,model=MODEL,scale=1,filter=[.5,.7],hz=50,walk='q12 for q12/onnx, candidate for joint/student',
       base=sha(source()),ext=sha(ext),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
       driver=fingerprint(__file__),keys=keys,params={n:(k,fingerprint(w) if w else '') for n,(k,w) in (variants or {}).items()})
    (dest/'plan.json').write_text(json.dumps(plan))
    if ext:(dest/'student.c').write_bytes(ext.encode())
    start=time.time()
    if trace:a=np.lib.format.open_memmap(dest/'obs.npy',mode='w+',dtype='f',shape=(len(keys),300,63))
    summary={n:Counter() for n in names}
    with ProcessPoolExecutor(workers,initializer=init,initargs=(ext,variants,'onnx' in names)) as pool,gzip.open(dest/'stats.gz','xb',compresslevel=2) as f:
        for i,(row,obs) in enumerate(pool.map(batch,((k,names,trace) for k in keys),chunksize=3)):
            if trace:a[i]=obs
            f.write(json.dumps(row,allow_nan=False,separators=(',',':')).encode()+b'\n')
            for n,r in row[1].items():summary[n].update(fall=r['fall'],done=r['done'],refused=r['refused'],limit='limit' in r['hard'])
            if (i+1)%512==0:print(tag,i+1,round(time.time()-start),summary,flush=True)
    if trace:a.flush()
    end=dict(n=len(keys),seconds=time.time()-start,summary=summary,sha=fingerprint(dest/'stats.gz'))
    (dest/'end.json').write_text(json.dumps(end));print(tag,end,flush=True)
def read(tag,folder=TMP):
    d=folder/tag
    assert fingerprint(d/'stats.gz')==json.loads((d/'end.json').read_text())['sha']
    with gzip.open(d/'stats.gz') as f:return [json.loads(l) for l in f]
if __name__=='__main__':
    launch(sys.argv[1],design(int(sys.argv[2]),int(sys.argv[3])),trace=True,workers=int(sys.argv[4]))
