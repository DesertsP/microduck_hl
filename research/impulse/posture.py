from .care import *
def pose(neck,head,yaw=0.,roll=0.,hip=0.,knee=0.,ankle=0.,spread=0.,body=0.,level=.45,base=.285):
    return [level,base,1.,body,0.,spread,hip,knee,ankle,neck,head,yaw,roll,0.,-spread,-hip,-knee,-ankle]
def heads():
    return [pose(0.,0.,level=2.,base=2.)]+[pose(a,b) for a in [-.8,0.,.66] for b in [-.8,0.,.8]]+[
      pose(a,b,yaw,roll) for a,b in [(-.8,.8),(.66,-.8),(.66,.8),(-.8,-.8)] for yaw,roll in [(-.8,-.31),(.8,.31)]]
def sample(tag='postures'):
    rng=np.random.default_rng(72)
    rows=anchor_rows(['forecast'])
    # Identical initial target until threshold crossing. No outcome selection.
    cases=[(c,b,t) for c,b,z,t,a in rows]
    cases=[cases[i] for i in rng.permutation(len(cases))[:1250]]
    opts=[FORECAST+g for g in heads()]
    run(tag,safety_src(),cases,opts,opts[0],68,6)
def results(name):
    cfg,z=load_run(name)
    a={tuple(c):(b,r,t,o) for c,b,r,t,o in anchor_rows(['forecast'])}
    group=np.array([a[tuple(c)][3][0] for c,b,t in cfg['cases']])
    baseline=np.array([b['peaks'] for c,b,t in cfg['cases']])
    for j in range(5):
        v=z[(group==j)&(z[:,0,0]>0)]
        u=z[(group==j)&(z[:,0,0]==0)]
        print(j,'n',len(v),len(u),'base',np.percentile(baseline[(group==j)&(z[:,0,0]>0)],[50],axis=0).round(0))
        print('head',np.median(v[:,:,4],axis=0).round().astype(int))
        print('body',np.median(v[:,:,6],axis=0).round().astype(int))
        print('lost',np.sum(u[:,:,0],axis=0).astype(int),'saved',np.sum(v[:,:,0]==0,axis=0))
if __name__=='__main__':sample();results('postures')

