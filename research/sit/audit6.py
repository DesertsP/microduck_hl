"""Run with python -m sit.audit6 on the archived results."""
from .audit5 import audit
from .score3 import show,verify
from .dist6 import rank6
from .review import read,root,json
if __name__=='__main__':
    for label in ['local6','pulse6','early6','join6','dev6']:rank6(label)
    show('confirm6')
    audit('confirm6','candidate')
    d=json.loads((root/'confirm6.json').read_bytes())
    p,r=read('dev6')
    assert p['params'][d['name']]==d['params']
    assert (root/'dev6/assist.c').read_bytes()==(root/'confirm6/assist.c').read_bytes()
    for label,arm in [('dev6',d['name']),('confirm6','candidate')]:
        p,r=read(label)
        for floor in ('wood','mat'):
            pairs=[(g['parent'],g[arm]) for k,g in r if k[4]==floor]
            print(label,floor,'changed trajectories',sum(a['trajectory']!=b['trajectory'] for a,b in pairs),
                'saved',sum(a['fall'] and not b['fall'] for a,b in pairs),
                'new',sum(b['fall'] and not a['fall'] for a,b in pairs))
