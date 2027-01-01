from .north import effect
from .stop5 import *
from .score3 import verify
def dev():
    rows=verify('stop7')
    y=np.load(CACHE/'v4train.npz')['y']
    l=np.array([-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61])
    x=132.06*y[:,:,19]+y[:,:,22:36]@l-6.41
    ticks=np.array([g['parent']['fall_tick'] or -999 for k,g in rows])
    angles=np.array([g['parent']['fall_pitch'] or 0 for k,g in rows])
    return rows,x,ticks,angles
def render():
    return fixed().split('/* Use projected excess')[0]+(HERE/'arrest.c').read_text()
def rank(name):
    p,rows=read(name)
    old={tuple(k):g for k,g in verify('stop7')}
    for k,g in rows:
        a=old[tuple(k)]
        for n in ('stock','parent'):assert a[n]['trajectory']==g[n]['trajectory']
        g['ONNX']=a['ONNX']
    out=[]
    for arm in rows[0][1]:
        v=[g[arm] for k,g in rows]
        out.append((sum(a['fall'] for a in v),-sum(effect(a) for a in v),arm,sum(g[arm]['fall'] and not g['parent']['fall'] for k,g in rows)))
    for z in sorted(out):
        if z in sorted(out)[:8] or z[2] in ('parent','stock','ONNX'):print(z,p['params'].get(z[2]))
if __name__=='__main__':
    rows,x,t,a=dev()
    ix=(t>0)&(a>0)&(t<110)
    ix[np.where((x[:,18:39].max(1)>8)&(a==0))[0][::6]]=True
    keys=[tuple(k) for i,(k,g) in enumerate(rows) if ix[i]]
    cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
    rng=np.random.default_rng(78)
    for i in range(100):
        cfg[f'f{i}']=[*np.round(rng.uniform([-.28,-.24,-.2,-.38],[.32,.34,.54,.3]),3),int(rng.choice([5,9,14,22])),1]
    launch('arrest',keys,cfg,render(),15,'unified')

