"""Archive verified 96-column traces, 5 ms contact signals and external mock messages."""
from .statistics import *
from .recovery import Sequence,entry
def save(name,src):
    rows=combined(name)
    dst=OUT/name/'traces';dst.mkdir(exist_ok=False)
    scene=Lab(True,walk=False,source=src)
    tasks=Sequence(src)
    labels={}
    def firstcase(label,test):
        for c,r in rows:
            a,b,t=[r['full_'+k] for k in ['base','test','execution']]
            if c[-1] and test(c,a,b,t):
                labels[label]=(c,r);return
    firstcase('new',lambda c,a,b,t:not a['fall'] and b['fall'])
    firstcase('saved',lambda c,a,b,t:c[1]!='stand' and a['fall'] and b['success'] and b['steps']>=2)
    firstcase('static',lambda c,a,b,t:c[1]=='stand' and a['fall'] and b['success'])
    firstcase('slide',lambda c,a,b,t:a['fall'] and not b['fall'] and 'slide' in b['hard'])
    firstcase('teacher',lambda c,a,b,t:c[1]!='stand' and b['fall'] and t['success'])
    firstcase('program',lambda c,a,b,t:c[1]!='stand' and b['success'] and t['fall'])
    firstcase('truncated',lambda c,a,b,t:False)
    for c,r in rows:
        if 'walk_base' in r and r['walk_base']['refuse']>=0 and r['walk_test']['fall']:
            labels['truncated']=(c,r);break
    both=[(c,r) for c,r in rows if c[-1] and r['full_base']['fall'] and r['full_test']['fall']]
    for label,index,sign in [('shield',0,-1),('head_loss',0,1),('trunk_loss',2,1)]:
        labels[label]=max(both,key=lambda z:sign*(z[1]['full_test']['peaks'][index]-z[1]['full_base']['peaks'][index]))
    traces={};series={}
    for label,(c,r) in labels.items():
        out={};curves={}
        for act in ['base','test','execution']:
            y,z,aux,s,x,seg,off=scene.simulate(c,act)
            assert sha(y.tobytes())==r['full_'+act]['hash']
            out[act]=y;out[act+'_contact']=z;out['inputs']=x
            curves[act]=np.c_[angles(y)[0],np.linalg.norm(y[:,16:18],axis=1),z[:,:,0].max(1),z[:,:,2].max(1),support(y)].round(3).tolist()
        traces[label]=dict(case=c,metrics=r)
        series[label]=dict(case=c,curves=curves)
        np.savez_compressed(dst/(label+'.npz'),**out)
    for label,fn in [('manual',lambda c,k,r:k==1 and meets(c,k,r) and abs(r['heading'])>1.),
        ('autonomous',lambda c,k,r:k==2 and meets(c,k,r) and abs(r['heading'])>1.),
        ('fault',lambda c,k,r:r['failure']>=0 and r['up']<0),
        ('relapse',lambda c,k,r:r['relapse']>=0)]:
        for c,k,f,r in read(name+'_task'):
            if not fn(c,k,r['test']):continue
            out={}
            for actor in ('base','test'):
                z,(y,q,log,x)=entry(c,k,f,actor,tasks)
                assert z==r[actor]
                out[actor]=y;out[actor+'_contact']=q;out[actor+'_service']=log;out['inputs']=x
            np.savez_compressed(dst/(label+'.npz'),**out)
            traces[label]=dict(case=c,kind=k,metrics=r)
            break
    for key,val in traces.items():val['sha256']=sha((dst/(key+'.npz')).read_bytes())
    (dst/'index.json').write_text(dump(traces))
    (dst/'series.json').write_text(dump(series))
    print('verified',list(traces))
if __name__=='__main__':
    from .finalsuite import restore
    save(sys.argv[1],restore())

