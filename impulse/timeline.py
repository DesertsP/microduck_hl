"""Small verified time series for the offline service viewer."""
from .recovery import Sequence,entry,angles,read,sha,np
from .resume_search import meets

def timelines(name,source):
    chosen={}
    for c,k,f,r in read(name+'_task'):
        t,b=r['test'],r['base']
        if t['jump']>.3901:chosen['jump']=max(chosen.get('jump',(0,)),(t['jump'],c,k,f,r),key=lambda x:x[0])
        if t['up']<0 and b['up']>=0 and t['fall']:chosen.setdefault('lost',(0,c,k,f,r))
        if t['walk']>=0 and not meets(c,k,t):chosen.setdefault('incomplete',(0,c,k,f,r))
        if meets(c,k,t) and abs(t['heading'])>1.:chosen.setdefault('manual' if k==1 else 'auto',(0,c,k,f,r))
        if c[1]=='stop' and t['up']>=0 and t['walk']<0:chosen.setdefault('stopped',(0,c,k,f,r))
    lab=Sequence(source)
    items={}
    for label in ['jump','lost','incomplete','manual','auto','stopped']:
        if label not in chosen:continue
        _,c,k,f,r=chosen[label]
        val=dict(case=c,kind=k)
        for a in ['base','test']:
            stat,(y,z,log,x)=entry(c,k,f,a,lab)
            assert stat==r[a] and sha(y.tobytes())==stat['hash']
            jumps=np.r_[0.,np.abs(np.diff(y[:,78:92],axis=0)).max(axis=1)]
            val[a]=dict(info=stat,values=np.c_[angles(y)[0].round(1),jumps.round(4),
                log[:,:2].astype(int),((y[:,15].astype(int)&16)>0),y[:,:2].round(3)].tolist())
            if a=='test':val['frame']=int(jumps.argmax()) if label=='jump' else max(0,stat['walk'],stat['up'],stat['failure'])
        items[label]=val
    return items
