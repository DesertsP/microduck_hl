"""Disclosed exploratory losses. Do not use for external validation."""
from .screen import *
from v2 import bank,trial as t,check
from .transfer import HEADER
from importlib import import_module

LOSSES=[(9662041,'long20','enter','base'),(9661001,'short30','enter','combo'),
        (9660061,'short20','splitR','base'),(9660005,'short14','patch','base'),(9660064,'short30','patch','base'),(9660102,'short30','enter','base')]
def main(name,*versions):
    p=OUT/name;p.mkdir(exist_ok=False)
    src=[import_module("v2.b."+q) for q in versions]
    d=dict(stage='counterexample',args=[name,*versions],launched_at=time.time(),cases=LOSSES,
      head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),script=digest(Path(__file__).read_bytes()),
      variants={m.__name__.split('.')[-1].upper():dict(source=m.C_SHA256,k=m.variants()) for m in src})
    (p/'design.json').write_text(json.dumps(d,indent=1))
    results=[]
    for ext,cases in ((False,LOSSES[2:]),(True,LOSSES[:2])):
        bank.start(ext)
        cache={case:bank.item(case) for case in cases}
        for case,(r,raw) in cache.items():
            assert r['obs_sha']==digest(raw)
            results.append(r)
        t.metrics=bank.ORIG_METRICS
        for model in src:
            t.initialize(model.source(),model.variants(),None,ext)
            for case,(base,raw) in cache.items():
                r=t.work(case)[0];r['delta']=check.pair(base,r)
                idx=r['first_trigger']
                if idx<0:assert base['trajectory']==r['trajectory']
                if idx>=0:
                    ob=np.frombuffer(raw,dtype='<f4').reshape(-1,75)
                    obs=np.ascontiguousarray(ob[:idx+1,:51],dtype=float)
                    h=np.zeros(296);phase=np.zeros(24)
                    dll=load_dll(model.source()+'\n'+HEADER)
                    dll.snapshot_b.argtypes=(ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p)
                    dll.snapshot_b.restype=ct.c_double
                    score=dll.snapshot_b(obs.ctypes.data,len(obs),h.ctypes.data,phase.ctypes.data)
                    o=obs[-1]
                    r['proxies']=[round(float(v),4) for v in (score,*o[:5],h[105],-h[80],np.sqrt(h[107]),phase[3],h[106],o[48],np.linalg.norm(np.delete(o[20:34],[5,6,7,8])))]
                results.append(r)
                print(case[0],r['actor'],idx,round(r['slip_mm'],1),r['success'],r['hard'],r.get('proxies'),flush=True)
    (p/'stats.jsonl').write_text(''.join(json.dumps(r,separators=(',',':'))+'\n' for r in results))
    end=dict(seconds=time.time()-d['launched_at'],n=len(results),sha256=digest((p/'stats.jsonl').read_bytes()))
    (p/'complete.json').write_text(json.dumps(end,indent=1))
if __name__=='__main__':main(*sys.argv[1:])
