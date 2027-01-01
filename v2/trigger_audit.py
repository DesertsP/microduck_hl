"""Development trigger diagnostics. No simulator-side variable contributes to
either predictor. Review the independent pre-intervention histories only."""
import json,numpy as np
from . import quick,elastic,rise,trial,check
from collections import Counter,defaultdict
def lookup(q):
    return tuple(q[k] for k in check.KEY)
def audit(bank,batch,actor):
    import ctypes as ct
    src=[elastic.source(),rise.source()]
    dlls=[ct.CDLL(str(trial.compile_text("qscan",s+quick.FAST))) for s in src]
    for lib in dlls:
        lib.signals.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p]
        lib.signals.restype=None
    buf=np.memmap(trial.OUT/bank/'obs.bin',mode='r',dtype='<f4').reshape(-1,75)
    def rows(p):return map(json.loads,(trial.OUT/p/'stats.jsonl').open())
    base={lookup(r):r for r in rows(bank)}
    groups=defaultdict(list)
    for r in rows(batch):
        if r['actor']!=actor or lookup(r) not in base:continue
        q=base[lookup(r)]
        a=check.pair(q,r)
        n=r['replay_at']+1
        if n<3:continue
        z=buf[q['offset']:q['offset']+q['calls']]
        assert trial.sha(z.tobytes())==q['obs_sha']
        v=np.empty((2,n,6),dtype='d')
        for i,lib in enumerate(dlls):
            lib.signals(z.ctypes.data,n,v[i].ctypes.data)
        w,y=v[:,-3:,:].mean(axis=1)
        metrics=[r['replay_at'],w[1],w[2],w[3],y[0],y[2],y[3],w[4],w[5]]
        if a['new_hard'] or a['lost']:
            print('hard' if a['new_hard'] else 'lost',q['kind'],q['task'],np.round(metrics,3))
        for label in ['new_hard','lost','rescued','full_rescue','base_pass']:
            if a[label]:groups[label].append(metrics)
    for k in ['rescued','full_rescue','base_pass']:
        if not groups[k]:continue
        print(k,len(groups[k]),np.round(np.percentile(groups[k],[10,50,90],axis=0),3))
if __name__=='__main__':
    import sys
    audit(*sys.argv[1:])
