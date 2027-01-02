"""Use the same causal gate as an archived candidate. Query the export
controller until the end of this DEVELOPMENT trajectory. Never deployed.
Both the state and all 96 columns of the pre-trigger trajectory must match.
"""
from .probe import *
from . import probe
from . import screen
from .prepare import load
import gzip,sys,subprocess

def test(item):
    row,tag,t,src=item
    original=trace(row,src)
    probe.d.play(t,500,0,probe.b.policies['export'])
    result,y,_=probe.b.run(*key(row),actor='swap',trace=True)
    assert np.array_equal(original[:t],y[:t])
    result.update(actor=tag,first_trigger=t,trigger=len(y)-t)
    return result

def main(name,batch,base,actor,model,workers):
    workers=int(workers)
    assert 1<=workers<=5
    path=OUT/name;path.mkdir(exist_ok=False)
    src=OUT/batch
    if not src.exists():src=Path('v2/b/evidence')/batch
    d=json.loads((src/'design.json').read_bytes())
    src_prog=src/'program.c.gz'
    if not src_prog.exists():src_prog=Path('v2/b/evidence/programs')/(d['source'][:16]+'.c.gz')
    code=gzip.decompress(src_prog.read_bytes()).decode()
    assert screen.digest(code.encode())==d['source']
    gate={actor:d['variants'][actor]}
    rr,O,_=load(base)
    mf=json.loads((OUT/base/'manifest.json').read_bytes())
    start=time.time()
    design=dict(teacher=True,source=d['source'],script=screen.digest(Path(__file__).read_bytes()),gate=gate,
           start=start,workers=workers,actor=actor,batch=batch,baseline=base,baseline_hash=mf['sha256'],
           head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
           hook=screen.digest(HOOK.encode()),model=screen.digest(Path(model).read_bytes()))
    (path/'design.json').write_text(json.dumps(design,indent=1))
    rows=[]
    with mp.get_context('spawn').Pool(workers,init,(model,path)) as pool,(path/'stats.jsonl').open('x') as f:
        it=((row,tag,t,Path(mf['source'])) for row,hits in screen.scan(rr,O,code,gate) for tag,t in hits)
        for row in pool.imap(test,it,chunksize=3):
            rows.append(row)
            f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
    info=screen.evaluate(rows,rr,gate)
    end=dict(seconds=time.time()-start,n=len(rows),total_cases=len(rr),totals=info,sha256=screen.digest((path/'stats.jsonl').read_bytes()))
    (path/'complete.json').write_text(json.dumps(end,indent=1))
    print(name,len(rows),end['seconds']);screen.show(info)
if __name__=='__main__':main(*sys.argv[1:])
