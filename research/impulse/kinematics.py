"""First verified landing, motion of both feet and actuator targets in RL rescues."""
from .queries import *
def describe(cases,frames,offset,indices):
    # indices of vertical load, geom position, raw targets, root pose.
    force,pos,act,body=indices
    vals=[]
    for c,w in zip(cases,frames):
        h=offset
        axis=np.r_[np.cos(c[4]*np.pi/4),np.sin(c[4]*np.pi/4)]
        foot=w[:,pos:pos+4].reshape(len(w),2,2)
        load=w[:,force:force+2]>.2
        landing=[]
        for leg in (0,1):
            held=0
            for i in range(h-1,min(len(w)-1,h+35)):
                if not load[i,leg]:held+=1
                else:
                    if held>=2 and load[i+1,leg]:
                        landing.append((i,leg));break
                    held=0
        j,l=min(landing) if landing else (None,None)
        t=w[h:h+15]
        cmd=t[:,act:act+14]
        delta=foot[h:h+15]-foot[h-1]
        progress=delta@axis
        torso=(t[:,body:body+2]-w[h-1,body:body+2])@axis
        # kinematic sign convention mirrors sagittal leg axes
        knee=np.maximum(cmd[:,3],-cmd[:,12]);roll=cmd[:,1]+cmd[:,10]
        v=[len(landing),np.max(progress)*1000,np.min(progress)*1000,
           np.max(progress-torso[:,None])*1000,np.max(abs(roll)),np.max(knee),
           np.max(np.abs(cmd[:,2]+cmd[:,11])),np.max(abs(cmd[:,4]+cmd[:,13])),
           np.max(np.linalg.norm(t[:,3:5],axis=1)),np.max(np.linalg.norm(t[:,:2],axis=1))]
        if j is None:v+=[np.nan]*4
        else:
            a=foot[j,l]-foot[h-1,l]
            b=w[j,body:body+2]-w[h-1,body:body+2]
            v+=[(j-h)*20,np.linalg.norm(a)*1000,1000*(a@axis),1000*((a-b)@axis)]
        vals.append(v)
    keys=['feet_landed','max_along_mm','min_along_mm','max_relative_mm','roll_gap','flexion','hip_gap','ankle_gap','tilt_sine','gyro','first_ms','stride_mm','along_mm','relative_mm']
    result=dict(n=len(cases),land=sum(v[0]>0 for v in vals))
    for key,a in zip(keys,np.asarray(vals).T):
        if np.isfinite(a).any():result[key]=np.nanpercentile(a,[25,50,75]).round(4).tolist()
    return result
def analyze():
    d=np.load(CACHE/'matched.npz');ids=d['ids'];w=d['frames']
    rows=read('teacher')
    keep=[i for i,j in enumerate(ids) if rows[j][0][-1] and rows[j][1]['full_base']['fall'] and not rows[j][1]['full_execution']['fall']]
    cases=[rows[ids[i]][0] for i in keep]
    result={'self':{name:describe(cases,w[keep,k],5,(69,71,34,62)) for k,name in enumerate(['base','export','execution'])}}
    rows=read('advice');a=np.load(CACHE/'advice.npy',mmap_mode='r')
    assert sha(a.tobytes())==json.loads((OUT/'advice/end.json').read_bytes())['archive']
    n=a.shape[1]
    for idx in [1,2,3,4]:
        for name,swap in [('gain',True),('loss',False)]:
            keep=[j for j in range(n) if rows[j][2]['fall']==swap and rows[j+idx*n][2]['fall']!=swap]
            if not keep:continue
            cases=[rows[j][0] for j in keep]
            key=str(rows[idx*n][1])+name
            result[key]={who:describe(cases,a[q,keep],4,(65,67,51,71)) for q,who in [(0,'local'),(idx,'teacher')]}
    (OUT/'advice/kinematics.json').write_text(json.dumps(result,indent=2))
    for name,pair in result.items():
        print(name,[(z['n'],z['land'],*[z.get(k,[None,None])[1] for k in ['first_ms','stride_mm','along_mm','relative_mm','flexion','hip_gap','ankle_gap','tilt_sine']]) for z in pair.values()])
if __name__=='__main__':analyze()

