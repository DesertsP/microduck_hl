"""Read-only validation of checked-in source/ledger, or one fresh A64/A65/A78 reproduction.
Run from repo root: python -m v2.a.recheck
Optional physics: python -m v2.a.recheck --rerun a65 fresh-name
"""
import argparse,csv,re
from .rollup import block, run, data, sha, seal, Path, OUT
from .policy import DIR, archived, source
from .paired import cohort, init_panel
import json

PANEL={"a64":("a63","c01",9626000,112),"a65":("a59","m00",9626400,56),
       "a78":("a76b","r00",9627900,84)}
PARAM={"a47":"a47","a48":"reversal","a59":"moderate","a63":"fused","a75":"deferred","a76b":"guarded"}

def get(name):
    assert re.fullmatch('[a-z0-9_-]+',name)
    return json.loads((DIR/(name+'.json')).read_text(encoding="utf8"))

def check(local=False):
    with (DIR/'index.csv').open(encoding='utf8') as f:
        rows=list(csv.DictReader(f))
    known=set()
    for r in rows:
        name=r['batch']
        assert name not in known;known.add(name)
        f=DIR/r['evidence']
        assert f==DIR/"evidence"/(name+".json")
        x=json.loads(f.read_text())
        assert x["audit"][0]==name
        assert x["audit"][12]==r["stats_sha256"]
        assert x["audit"][13]==r["design_sha256"]
        assert int(r["simulations"])==int(r["cases"])*int(r["variants"])
        if local:
            files=seal(OUT/name)
            assert files["stats.jsonl"]==r["stats_sha256"]
            assert files["design.json"]==r["design_sha256"]
        if name in PARAM:
            program=archived(name)
            assert r["candidate_source_sha256"]==sha(program.encode())
            v=get(PARAM[name])
            assert v=={name+k:x for k,x in x["variants"].items() if x is not None}
        if name in PANEL:
            version,var,first,n=PANEL[name]
            obs=json.loads((DIR/"evidence"/(name+"_full.json")).read_text())
            assert obs["all"]["pairs"]==len(list(cohort(first,n)))==int(r["cases"])
            assert obs["source"]==sha(archived(version).encode())==r["candidate_source_sha256"]
            assert obs["params"]==get(PARAM[version])[version+var]
            assert obs["data"]["stats.jsonl"]==r["stats_sha256"]
    assert source()==archived("a76b") and get("variants")==get("guarded")
    print(len(rows),"batches",sum(int(x['simulations']) for x in rows),"physical episodes")
    print("default controller SHA-256",sha(source().encode()))

def reproduce(origin,name):
    if origin not in PANEL or not re.fullmatch('[a-z0-9_-]+',name):raise ValueError("unknown origin or name")
    version,var,start,n=PANEL[origin]
    src=archived(version)
    ref=json.loads((DIR/'evidence'/(origin+'_full.json')).read_text())
    knobs=get(PARAM[version])[version+var]
    assert sha(src.encode())==ref["source"] and knobs==ref["params"]
    tag=version+"-"+var
    run(name,{"code":None,tag:knobs},list(cohort(start,n)),src,initializer=init_panel,
        extra={"reproduce":origin,"individuals":n,"first":start})
    measurements=data(name)
    score=block(measurements["code"],measurements[tag])
    print(json.dumps(score,indent=1))
    if score!=ref["all"]:raise ValueError("task summary changed")
    if seal(OUT/name)["stats.jsonl"]!=ref["data"]["stats.jsonl"]:
        raise ValueError("different raw episode bytes, compare environment and trajectories")

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--local',action='store_true',help='also check the original local stats and design files')
    parser.add_argument('--rerun',nargs=2,metavar=('ORIGIN','NEW_BATCH'))
    args=parser.parse_args()
    check(args.local)
    if args.rerun:reproduce(*args.rerun)

