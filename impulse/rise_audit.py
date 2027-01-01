"""Trace single-attempt failures, including those that reached upright only briefly."""
from .recovery import *
from .fusion import fused
def summarize(name='reentry'):
    rows=read(name);src=fused()
    world=Sequence(src)
    cfg=world.rt.params[160:176]
    print('rise',cfg)
    out=[]
    for c,k,f,j in rows:
        b=j['test']
        if b['reason']!=8:continue
        z,(y,q,log,x)=entry(c,k,f,'test',world)
        assert z['hash']==b['hash']
        start=first(log[:,0]==5)
        fail=z['failure']
        tilt=angles(y)[0][start:fail]
        turning=np.linalg.norm(y[start:fail,16:19],axis=1)
        r=dict(case=c,kind=k,n=len(tilt),failure=fail,at=start,minimum=round(float(tilt.min()),2),
          samples=tilt[::10].round(2).tolist(),tilt=round(float(tilt[-1]),2),slow=int(np.sum((tilt<8)&(turning<.5))),
          pitch=y[start:fail:10,19].round(3).tolist(),side=y[start:fail:10,20].round(3).tolist())
        out.append(r)
    print(len(out),np.percentile([z['minimum'] for z in out],[0,10,25,50,75,90,100]))
    print('final',np.percentile([z['tilt'] for z in out],[0,10,25,50,75,90,100]))
    print('upright ticks',np.percentile([z['slow'] for z in out],[0,10,25,50,75,90,100]))
    print('pitch',np.percentile([z['pitch'] for z in out],[10,50,90],axis=0).round(2))
    (OUT/name/'rise_audit.json').write_text(dump(out))
if __name__=='__main__':summarize()

