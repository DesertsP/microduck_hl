"""Compare identical candidates over separate DEVELOPMENT subsets.
Use paired case counts, never a composite of different controllers.
"""
from .screen import OUT,HERE,changes,key,digest
from .probe import data
from .prepare import load
from v2 import check
from collections import Counter,defaultdict
import json,gzip,sys
from pathlib import Path

def rows_of(label):
    folder=OUT/label
    design=json.loads((folder/'design.json').read_bytes())
    results=json.loads((folder/'complete.json').read_bytes())
    src=design['baseline']
    base=(OUT.parent/src) if design.get('pressure') else Path(json.loads((OUT/src/'manifest.json').read_bytes())['source'])
    assert digest((base/'stats.jsonl').read_bytes())==design['baseline_hash']
    assert digest((folder/'stats.jsonl').read_bytes())==results['sha256']
    return design,{key(r):r for r in data(base)},data(folder)

def review(labels):
    allbase=Counter()
    meta={}; counts={};deltas={}
    seen=set()
    groups=[]
    for label in labels:
        design,src,rows=rows_of(label)
        if seen&set(src):raise RuntimeError('overlapping cohorts')
        seen.update(src)
        allbase.update(dict(n=len(src),fall=sum(r['fall'] for r in src.values()),
                            matfall=sum(r['fall'] for r in src.values() if r['kind']=='mat'),
                            woodpass=sum(r['success'] for r in src.values() if r['kind']=='wood')))
        for tag,v in design['variants'].items():
            fp=(design['source'],tuple(v))
            if tag in meta and meta[tag]!=fp:raise RuntimeError('mixed sources')
            meta[tag]=fp
        groups.append(set(design['variants']))
        for r in rows:
            a=src[key(r)]
            diff=changes(a,r)
            extra=check.pair(a,r)
            d=counts.setdefault(r['actor'],Counter())
            d.update(diff)
            d.update(active_pass=extra['on_success'],mat=int(r['kind']=='mat')*diff['saved'],
                     mat_new=int(r['kind']=='mat')*diff['new'],mat_full=int(r['kind']=='mat')*diff['full'],
                     jump=extra['new_jump'],flags=extra['new_hard'])
            deltas.setdefault(r['actor'],Counter()).update({label+'_'+r['kind']:diff['gain']-diff['loss']})
    print('DEVELOPMENT',labels,allbase)
    print('tag active active_pass saved full gain loss wood_change new_fall flags slide jump mat_saved mat_full mat_new decreases_by_group')
    for tag in sorted(set.intersection(*groups)):
        d=counts.get(tag,Counter())
        fields='active active_pass saved full gain loss wdiff new flags slide jump mat mat_full mat_new'.split()
        print(tag,*(d[k] for k in fields),dict(-deltas.get(tag,Counter())))
if __name__=='__main__':review(sys.argv[1:])
