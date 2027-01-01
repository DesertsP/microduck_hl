"""Fit a bounded phase-dependent residual on development observations only."""
from .teacher import *
def train():
    p,rows=read('qdev')
    assert max(k[0] for k,g in rows)<9931000
    policy=sm.model('sitstand')
    b.init((HERE/'dual.c').read_text(),{'stock':p['params']['medium']},'unified')
    points=[]
    for k,g in rows:
        if k[0]>=9930016 or k[3] in ('drop','combo'):continue
        seed,wait,prior,stress,kind,alpha,low=k
        cache=[]
        original=b.bench.run
        def capture(*args,**kw):
            a,y=original(*args,**kw)
            cache.append(y)
            return a,y
        with patch.object(b.bench,'run',capture):
            a=b.work(k)[1]['stock']
        y=cache[0]
        assert a['trajectory']==g['medium']['trajectory']
        start=a['rise_start']
        for j in range(14,55):
            i=start+j
            obs=np.r_[y[i,16:50],y[i-1,50:64],np.zeros(13)].astype('f')
            pitch=np.arctan2(obs[3],-obs[5])
            if abs(pitch)>.17 or abs(obs[1])>1.5:continue
            raw=policy(obs)
            delta=raw-y[i,50:64]
            proj=np.r_[.5*(delta[2:5]-delta[11:14]),delta[5]]
            points.append([j,pitch,obs[1],*proj])
    points=np.array(points)
    coeff=[]
    for lo,hi in [(14,25),(25,40),(40,55)]:
        group=points[(points[:,0]>=lo)&(points[:,0]<hi)]
        X=np.column_stack([np.ones(len(group)),group[:,1:3]])
        W=np.linalg.solve(X.T@X+np.diag([1,.5,8]),X.T@group[:,3:].clip(-.4,.4))
        print(lo,len(group),W.round(3))
        coeff.append(W.round(5).tolist())
    (HERE/'linear.json').open('x').write(json.dumps(dict(source='qdev/medium',model=sm.audit('sitstand')['sha256'],n=len(points),coef=coeff)))
if __name__=='__main__':train()
