"""Strictly nested first-intervention veto over the B76 rule.
Do not apply grid_b's broader precursor times as exact activations.
Independently simulate every parent trigger and every prior refusal. Require
each output trajectory hash to match exactly q09 (veto) or B76 (retained).
No reclassification of prior failures. Never used for official validation.
"""
from .summary import rows_of
from .screen import *
from . import b76,pressure
from .serial import Serial
from importlib import import_module
from terrain import bench as world,panel

def rerun(tag,parent):
    cfg,base,prior=rows_of(parent)
    assert cfg['source']==b76.C_SHA256 and cfg['variants']==b76.variants()
    pressure_mode=cfg.get('pressure',False)
    if not parent.endswith('76'):raise ValueError(parent)
    label=parent[:-2]+str(tag)
    mod=import_module('.b'+str(tag),__package__)
    src=mod.source()
    variants=mod.variants()
    name,k=next(iter(variants.items()))
    assert len(variants)==1 and mod.C_SHA256==digest(src.encode())
    root=OUT/label
    root.mkdir(exist_ok=False)
    script=digest(Path(__file__).read_bytes())
    pointer=digest((OUT/parent/'stats.jsonl').read_bytes())
    d=dict(launched_at=time.time(),baseline=cfg['baseline'],baseline_hash=cfg['baseline_hash'],
            workers=1,full=False,match='',pressure=pressure_mode,extended=cfg.get('extended',False),
            head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
            source=mod.C_SHA256,script=script,variants=variants,nested_parent=parent,nested_hash=pointer)
    (root/'design.json').write_text(json.dumps(d,indent=1))
    (root/'program.c.gz').write_bytes(gzip.compress(src.encode(),mtime=0))
    world.commands=panel.original_commands
    world.source=panel.original_source
    world.runscore=pressure.t.base_score
    if pressure_mode:
        pressure.t.initialize(src,variants,None,d['extended'])
        b=pressure.t.sim
    else:
        b=Bench(adaptive=False)
        b.ctrl=load_dll(src);b.policies['adaptive']=b.ctrl.adaptive
    rows=[]
    with (root/'stats.jsonl').open('xb') as f:
        for r in prior:
            case=key(r);q=base[case]
            pressure.t.material=q['kind']
            v=b.run(*case,actor='adaptive',knobs=k)
            v['actor']=name
            if v['trigger']:
                assert v['first_trigger']==r['first_trigger'] and v['trajectory']==r['trajectory'],(case,name,'B76')
            else:
                assert v['first_trigger']==-1 and v['trajectory']==q['trajectory'],(case,name,'q09')
            rows.append(v)
            f.write(pressure.t.encode(v)+b'\n')
    info=evaluate(rows,list(base.values()),variants)
    end=dict(seconds=time.time()-d['launched_at'],n=len(rows),total_cases=len(base),source=d['source'],totals=info,
             sha256=digest((root/'stats.jsonl').read_bytes()))
    (root/'complete.json').write_text(json.dumps(end,indent=1))
    print(label,end['n'],round(end['seconds'],1),flush=True);show(info)
def main(tag,*labels):
    if tag not in ('80','81','82','83','84','85'):raise ValueError('only nested fixed candidates')
    for parent in labels:rerun(tag,parent)
if __name__=='__main__':main(*sys.argv[1:])
