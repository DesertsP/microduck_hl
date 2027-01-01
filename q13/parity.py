"""Replay the integrated q13 ABI on the existing frozen V6 evaluation panel."""
from .candidate import *
from sit import bench as b
from sit.score3 import verify
from sit.north import effect
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from collections import Counter
def setup():
    src=build()
    host=b.h.bridge_source()
    host=host[host.index('typedef int (*WalkStep'):host.index('static double gains[6]')]
    tail=b.h.bridge_source().split('API int replay(')[1]
    tail=tail.replace('if(!status && t>=100)status=assist(p,s,t,o,u);','')
    assert 'assist(' not in tail
    bridge=src+'\n'+host+'\nAPI void configure(const double*g){}\nAPI int replay('+tail
    walk=src+'''
API void tune(const double*k){}
API int adaptive(const double*p,double*s,const double*o,double*u){return duck_step(p,s,o,u,HEALTH);}
'''
    def integrated(*args):
        with patch.object(b.h,'bridge_source',lambda:bridge):
            return b.h.Harness(walk,[0]*12)
    with patch.object(b,'setup',integrated):
        b.init('',{'stock':[0]*6},'unified')
def replay(k):return b.work(k)[1]['stock']
if __name__=='__main__':
    rows=verify('confirm6')
    stats=Counter()
    with ProcessPoolExecutor(10,initializer=setup) as pool:
        for (k,g),v in zip(rows,pool.map(replay,[k for k,g in rows])):
            assert v['trajectory']==g['candidate']['trajectory'],k
            assert v['hard']==g['candidate']['hard'] and v['errors']==g['candidate']['errors']
            stats.update(n=1,fall=v['fall'],complete=effect(v))
    assert stats['n']==2688
    print(stats)
    with (HERE/'parity.json').open('x') as f:json.dump(dict(source=sha(build()),**stats),f)
