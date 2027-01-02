"""Observable progress after a disturbance, with no credit for passive sliding."""
from .study import *
def recovery_time(c,d,r):
    y,z,_,s,x,seg,off=d
    t=c[3];end=seg[0][1]
    cmd=seg[0][2]
    side=support(y)
    ix=np.flatnonzero(side)
    changes=ix[1:][np.diff(side[ix])!=0]
    hits=changes[changes>=t]
    r['transitions']=[int(v-t) for v in hits[:3]]
    idx=first((side[t:]!=0)&(side[t:]!=side[t-1]))
    r['load_ms']=(idx+1)*20 if idx>=0 else -1
    r['recovered_ms']=-1
    r['recovery']='standing' if c[1]=='stand' else 'cancelled' if c[1]=='stop' else 'pending'
    if r['fall'] or r['refuse']>=0:
        r['recovery']='fallen' if r['fall'] else 'refused'
        return
    if r['recovery']!='pending':return
    start=max(t+30,off)
    if start+40>end:
        r['recovery']='expired'
        return
    # First complete 800 ms window after the initial recovery interval.
    # Use support transitions, goal-axis progress and a loaded-slip bound.
    tilt,yaw=angles(y)
    pos=y[:,0]+1j*y[:,1]
    body=np.diff(pos)*np.exp(-.5j*(yaw[:-1]+yaw[1:]))
    axis=2 if cmd[2] else 1 if cmd[1] else 0
    requested=cmd[axis]
    distance=[body.real,body.imag,np.diff(yaw)][axis]*np.sign(requested)
    i=np.arange(start,end-39)
    def sums(arr):
        cs=np.r_[0.,np.cumsum(arr)]
        return cs[i+40]-cs[i]
    progress=sums(np.r_[0.,distance])
    slide=sums(np.sum((y[:,7:9]>.2)*y[:,11:13],axis=1))
    a=np.zeros(len(y));a[changes]=1.
    threshold=.1 if axis==2 else .015
    valid=(progress>=max(.12*.8*abs(requested),threshold))&(sums(a)>=2)&(sums(tilt>18)==0)
    if axis!=2:valid&=progress>slide
    else:valid&=slide<.05
    onset=first(valid)
    if onset>=0:
        r['recovery']='resumed'
        r['recovered_ms']=int(i[onset]+40-t)*20
    elif np.max(tilt[end-12:end])<8 and not np.any(side[end-12:end]):
        r['recovery']='quiet'
    else:r['recovery']='unconfirmed'
