"""Paired replay of disclosed development counterexamples only."""
from .screen import *
from importlib import import_module
from .prepare import obs
from .fit import schedule
from v2 import check
def main(name,*names):
    p=OUT/name
    p.mkdir(exist_ok=False)
    scenarios=[(9626950,'short14','splitR','base'),(9626028,'short20','mat','base')]
    src=[import_module('.'+n,__package__) for n in names]
    d=dict(stage='counterexample',command='python -m v2.b.direct COPY '+' '.join(names),args=[name,*names],launched_at=time.time(),cases=scenarios,
      head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),script=digest(Path(__file__).read_bytes()),
      variants={m.__name__.split('.')[-1].upper():dict(source=m.C_SHA256,k=m.variants()) for m in src})
    (p/'design.json').write_text(json.dumps(d,indent=1))
    b=Bench(adaptive=False)
    results=[]
    for case in scenarios:
        base,y,aux=b.run(*case,actor='code',trace=True)
        rows=[base]
        o=obs(base,y)
        for m in src:
            dll=load_dll(m.source());b.ctrl=dll;b.policies['adaptive']=dll.adaptive
            tag,k=next(iter(m.variants().items()))
            r,z,aux=b.run(*case,actor='adaptive',knobs=k,trace=True)
            r['actor']=tag
            idx=r['first_trigger']
            if idx<0:assert base['trajectory']==r['trajectory']
            else:assert np.array_equal(z[:idx],y[:idx])
            r['delta']=check.pair(base,r)
            rows.append(r)
        at=rows[1]['first_trigger']
        if at>=0:
            for a in rows:
                a['dominance_mm']=float(abs(schedule(o[at:at+1])[0,1])*8.)
                a['speed_norm']=float(np.linalg.norm(np.delete(o[at,20:34],[5,6,7,8])))
        print(case,[(r['actor'],r['first_trigger'],r['success'],r['errors'],round(r['slip_mm'],2),round(r['tilt'],2),r['hard']) for r in rows],rows[0].get('dominance_mm'),rows[0].get('speed_norm'),flush=True)
        results+=rows
    (p/'stats.jsonl').write_text(''.join(json.dumps(r,separators=(',',':'))+'\n' for r in results))
    end=dict(seconds=time.time()-d['launched_at'],n=len(results),sha256=digest((p/'stats.jsonl').read_bytes()))
    (p/'complete.json').write_text(json.dumps(end,indent=1))
if __name__=='__main__':main(*sys.argv[1:])
