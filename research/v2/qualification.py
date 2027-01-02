"""Run one complete development motion bundle; abort scheduling if a hard
gate already failed. Never used for the final held-out experiment.
"""
from . import trial as t,check
import argparse,json,time,subprocess,sys
from pathlib import Path
def main():
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('bundle',type=Path)
    p.add_argument('--start',type=int,choices=(9660000,9665000),default=9660000)
    p.add_argument('--count',type=int,default=128)
    p.add_argument('--workers',type=int,default=6)
    p.add_argument('--suite',nargs='+',choices=('main','stresses','forward','regress'),default=['stresses','forward','main','regress'])
    p.add_argument('--full',action='store_true')
    p.add_argument('--model',type=Path)
    a=p.parse_args()
    b=a.bundle
    meta=json.loads((b/'proposal.json').read_bytes())
    src=(b/'source.c').read_text('utf8')
    knobs=json.loads((b/'knobs.json').read_bytes())
    actor=meta['actor']
    check.require(meta['stage']=='development' and meta['source']==t.sha(src.encode()),"source")
    check.require(set(knobs)=={actor} and src.startswith(t.BASE),"one candidate with unchanged base")
    for i,suite in enumerate(a.suite):
        batch=a.name+'_'+suite
        if suite=='regress':
            from .regress import audit
            subprocess.run([sys.executable,'-B','-m','v2.regress.run','--name',batch,
                     '--source',str(b/'source.c'),'--knobs',str(b/'knobs.json'),
                     '--start',str(a.start+3000),'--count','16','--workers',str(a.workers)],check=True)
            s=audit.verify(t.OUT/'regress'/batch)
            ok=s['pass_regression']
            print(batch,s['totals'],ok,flush=True)
        else:
            cfg=dict(code=None,**knobs)
            ref=a.model if suite=='main' else None
            if ref:cfg.update(export=None,execution=None)
            path=t.begin(batch,t.cases(suite,a.start,a.count),cfg,src,a.workers,ref,suite!='main',
                     args=['v2.qualification',a.name,str(b),'--start',a.start,'--count',a.count,
                     '--workers',a.workers,'--suite',suite]+(['--model','<model>'] if ref else []))
            d,g,e=check.read(path)
            report=check.audit(g,actor)
            ok=report['protected_gates']
            print(batch,ok,report['mat_reduction'],report['regress'],report['cross_regress'],report['counts'],flush=True)
        if not ok and not a.full:
            print(batch,'not promoted',flush=True)
            break
if __name__=='__main__':main()
