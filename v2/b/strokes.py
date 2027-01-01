"""Reconstruct loaded-slip episodes from a completed development bank."""
import gzip,json,hashlib
from .pressure import OUT,t
from .diagnose import slip_info
from .probe import data,key
from .screen import changes
import numpy as np
def stroke(batch):
    root=OUT/batch
    d=json.loads((root/'design.json').read_bytes())
    code=gzip.decompress((root/'program.c.gz').read_bytes()).decode()
    assert hashlib.sha256(code.encode()).hexdigest()==d['source']
    src={key(r):r for r in data(OUT.parent/d['baseline'])}
    t.initialize(code,d['variants'],None,d['extended'])
    seen=set()
    for r in data(root):
        b=src[key(r)]
        if not changes(b,r)['bad'] or r['trajectory'] in seen:continue
        seen.add(r['trajectory'])
        t.material=r['kind']
        stats,y,aux=t.sim.run(*key(r),actor='adaptive',knobs=d['variants'][r['actor']],trace=True)
        assert stats['trajectory']==r['trajectory']
        j=r['first_trigger']
        a,z,side,mm=slip_info(y)
        soft=(float(aux[j,side])>.5)
        pe=y[max(0,a):z+1,11+side]*1000
        before=sum(y[a:j,11+side])*1000
        p=int(np.argmax(pe))+a
        print(r['seed']%10000,r['task'],r['kind'],int(b['fall']),j, (b['first10'] or 0)-j,
             (a-j,p-j,z-j), '%.1f+%.1f p%.1f'%(before,mm-before,max(pe)),
             np.round(y[j,[17,19,20]],2))
if __name__=='__main__':
    import sys
    stroke(sys.argv[1])
