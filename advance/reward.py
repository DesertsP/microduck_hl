"""Offline physical outcomes. Never passed to the control callback."""
from .study import *
def motion(y,i,j,cmd):
    if i>=j or j>=len(y):return None
    y=y[i:j+1]
    _,yaw=angles(y)
    d=y[:,0]+1j*y[:,1]
    delta=(np.diff(d)*np.exp(-.5j*(yaw[:-1]+yaw[1:]))).sum()
    sign=1 if sum(cmd)>=0 else -1
    axis=2 if cmd[2] else 1 if cmd[1] else 0
    proj=[delta.real,delta.imag,yaw[-1]-yaw[0]][axis]*sign
    speed=proj/((j-i)*.02)
    gain=speed/max(.001,abs(cmd[axis]))
    steps=switches(support(y))
    loaded=y[:,7:9]>.2
    slip=float((y[:,11:13]*loaded).sum())
    return dict(speed=round(float(speed),6),gain=round(float(gain),5),steps=int(steps),
                actual=[round(float(v),6) for v in (delta.real,delta.imag,yaw[-1]-yaw[0])],
                slip=round(slip,6))
def signals(y,i,j):
    z=y[i:j]
    if not len(z):return None
    tilt,_=angles(z)
    upright=np.where(tilt>90.,0.,np.exp(-np.sin(np.deg2rad(tilt))**2/.05))
    av=np.linalg.norm(z[:,16:18],axis=1)
    height=np.minimum(z[:,2],.115)
    time=np.arange(len(z))[:,None]+1
    air=time-np.maximum.accumulate(np.where(z[:,7:9]>.2,time,0),axis=0)
    slip=(z[:,11:13]*(z[:,7:9]>.2)).sum(1)
    diff=np.diff(z[:,78:92],axis=0)
    return {k:round(float(v),6) for k,v in dict(up=upright.mean(),du=upright[-1]-upright[0],
           height=height[-1]-height[0],rate=np.sqrt(np.mean(av**2)),peak=av.max(),
           air=np.mean(((air>=7)&(air<=15)).sum(1)),slip=slip.sum(),
           jerk=np.sum(diff**2)/len(z),limit=np.mean((z[:,15].astype(int)&1)!=0)).items()}
def augment(c,d,r):
    y,z,_,s,x,seg,off=d
    t=c[3]
    a,b,cmd=seg[0]
    if len(y)<=b or r['refuse']>=0 and len(y)<350:return
    r['pre']=motion(y,t-21,t-1,cmd)
    r['whole']=motion(y,a-1,b-1,cmd)
    r['after']=motion(y,max(off,t+30)-1,b-1,cmd)
    r['stop']=motion(y,b-1,len(y)-1,cmd)
    r['frames']=int(np.sum((y[:,15].astype(int)&1)!=0))
    r['axes']=np.count_nonzero(np.abs(y[:,64:78]-y[:,78:92])>1.e-7,axis=0).tolist()
    r['ready']=bool(np.all(y[-25:,7:9]>=.2) and np.max(np.linalg.norm(y[-25:,:2]-y[-26,:2],axis=1))<.01)
    r['windows']=[signals(y,t+i,t+j) for i,j in [(0,5),(5,15),(15,30),(30,55)]]
    if z is not None:
        f=z.reshape(-1,16)[:,:4]
        r['short']=[round(float(f[q:q+20,j].sum()*.005),6) if (q:=first(f[:,j]>.2))>=0 else 0. for j in range(4)]
def dense(c,d,r):
    y=d[0];t=c[3]
    sig=signals(y,t,t+50)
    m=motion(y,49,249,d[5][0][2])
    if not sig or not m:return 0.
    # Smooth tie-breaker for the search. Units differ from the training task.
    return float(.34*sig['up']+.15*np.exp(-sig['rate']**2/4)+.08*np.exp(-sig['slip']/.05)+
           .04*sig['air']+.06*np.exp(-sig['jerk']/.15)+.03*(1-sig['limit'])+
           .2*np.clip(m['gain'],0,1)+.1*min(m['steps']/6,1))

