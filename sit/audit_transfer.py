"""Reconcile paired keys and archived simulation hashes. No physics rerun."""
from .north import *
def audit():
    records={}
    for name in ['nndev','nnconfirm','nntrial','nnsecond']:
        p,x=nn(name)
        assert p['model']['sha256']=='1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50'
        for k,v in x:
            assert tuple(k) not in records
            records[tuple(k)]=[v]
    baseline={}
    for name in ['motion1','motion2','phase','residual','save','transfer','together','brake','settle','select','trial','second']:
        p,y=read(name)
        assert p['walk_parent']=='unified'
        for k,g in y:
            key=tuple(k)
            assert key in records
            assert baseline.setdefault(key,g['stock']['trajectory'])==g['stock']['trajectory']
            assert len({v['prepare_hash'] for v in g.values()})==1
            records[key].append(g)
    assert all(len(v)>=2 for v in records.values())
    print(len(records),'paired keys, repeated q09 trajectories identical')
if __name__=='__main__':audit()
