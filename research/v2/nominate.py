"""Verify a single complete set of development evidence before the one freeze.
This program has no access to the held-out records. Run without --write to audit.
"""
from . import trial as t,check
from .regress import audit as extra
from pathlib import Path
import json, argparse, subprocess, datetime

def inspect(main,stresses,forward,regress,actor):
    reports={}
    src=(main/'source.c').read_bytes()
    sha=t.sha(src)
    ref=None
    ready=True
    for panel,path in (("main",main),("stresses",stresses),("forward",forward)):
        d,g,e=check.read(path)
        check.require(d["stage"]=="development" and d["extended"]==(panel!="main"),"stage")
        check.require(all(9610000<=k[0]<9670000 for k in g),"development only")
        check.require(d["controller"]==sha and actor in d['variants'] and d['variants'][actor] is not None,"different source")
        if ref is None:ref=d['variants'][actor]
        check.require(d['variants'][actor]==ref,"different knobs")
        if panel=='main':
            seeds=sorted(set(k[0] for k in g))
            check.require(set(g)==set(t.cases(panel,seeds[0],len(seeds))),"incomplete tasks")
        else:
            shift=1000 if panel=='stresses' else 2000
            check.require(set(g)==set(t.cases(panel,min(k[0] for k in g)-shift,0)),"incomplete extra")
        a=check.audit(g,actor)
        ready=ready and a['protected_gates']
        reports[panel]=dict(batch=d['batch'],sha256=e['sha256'],controller=sha,gate=a['protected_gates'],
             n=len(g),version=d['version'],counts=a['counts'],mat_reduction=a['mat_reduction'],
             regress=a['regress'],cross_regress=a['cross_regress'])
    r=extra.verify(regress)
    d=json.loads((regress/'design.json').read_bytes())
    check.require(d['stage']=='development' and d['panel']=='full' and not d['monitor'],"regress development")
    check.require(d['controller']==sha and d['knobs']==ref and d['actor']==actor,"different regression program")
    ready=ready and r['pass_regression']
    reports['regress']=dict(batch=d['batch'],sha256=json.loads((regress/'complete.json').read_bytes())['sha256'],
        controller=sha,gate=r['pass_regression'],version=d['version'],counts=r['totals'])
    return src,ref,reports,bool(ready)

def main():
    p=argparse.ArgumentParser()
    for panel in ('main','stresses','forward','regress'):p.add_argument('--'+panel,type=Path,required=True)
    p.add_argument('--actor',required=True)
    p.add_argument('--write',action='store_true')
    p.add_argument('--lineage')
    a=p.parse_args()
    src,k,reports,ready=inspect(a.main,a.stresses,a.forward,a.regress,a.actor)
    for name,c in reports.items():
        print(name,c['batch'],c['gate'],c.get('mat_reduction'),c.get('regress'),c.get('cross_regress'))
    if not a.write:return 0 if ready else 1
    check.require(ready and a.lineage,"veto or missing lineage")
    check.require(src.startswith(t.BASE.encode()),"q09 base source must remain intact")
    check.require((reports["main"]['mat_reduction'] or 0)>0,"no improvement")
    p=t.ROOT/'v2/final'
    packet=dict(actor=a.actor,source=t.sha(src),knobs=k,lineage=a.lineage,
        frozen_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        commit_before_freeze=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        protocol=t.sha((t.ROOT/'v2/PROTOCOL.md').read_bytes()),development=reports,
        challenge="V2 stability, independent simulation only")
    p.mkdir(exist_ok=False)
    (p/'source.c').write_bytes(src)
    t.put(p/'knobs.json',{a.actor:k})
    t.put(p/'freeze.json',packet)
    print(a.actor,t.sha(src))
    return 0
if __name__=='__main__':raise SystemExit(main())
