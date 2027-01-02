"""Post-freeze sensitivity checks. No replacements for the registered denominators."""
from .statistics import *
from .finalsuite import restore,now,batch,tasks
from .results import recovery_summary
from .recovery import Sequence,entry

EXTRA=[.04,.09,.19,.29,.39,.49,.61,.84,1.,1.2]
KEYS=['full_base','full_test','full_execution']

def dense(name,original,src):
    execute(name,grid(8310000,1296,EXTRA,False),['base','test','execution'],['full'],9,src)
    a=read(name)
    b=combined(original)
    cases=sorted(a+b,key=lambda x:(x[0][0],x[0][-1]))
    assert len(set(tuple(c) for c,r in cases))==1296*17
    assert len({tuple(c[:-1]) for c,r in cases})==1296
    for c,r in cases:
        assert all(r[k]['prefix']==cases[(c[0]-8310000)*17][1][k]['prefix'] for k in KEYS)
    groups={'extra':a,'low':[(c,r) for c,r in a if c[-1]<.14],
            'upper':[(c,r) for c,r in a if c[-1]>.68]}
    groups.update({str(v):[(c,r) for c,r in a if c[-1]==v] for v in EXTRA})
    report={k:group(rows,KEYS) for k,rows in groups.items()}
    report['dense'],x=capacity(cases,KEYS)
    report['coarse_plus_upper'],_=capacity([(c,r) for c,r in cases if c[-1] not in EXTRA or c[-1]>.68],KEYS)
    report['new']=[c for c,r in a if r['full_test']['fall'] and not r['full_base']['fall']]
    (OUT/name/'summary.json').write_text(dump(report))
    print(report['dense'],len(report['new']))

def inspect(prefix,src,with_faults=False):
    rows=read(prefix+'_task')
    report=recovery_summary(prefix,with_faults)
    world=Sequence(src)
    out=[]
    folder=OUT/(prefix+'_task')
    for c,k,f,r in rows:
        b,t=r['base'],r['test']
        reasons=[]
        if t['jump']>.3901:reasons.append('jump')
        if b['up']>=0 and t['fall'] and t['up']<0:reasons.append('lost')
        if not b['fall'] and t['fall']:reasons.append('new')
        if t['relapse']>=0:reasons.append('relapse')
        if t['walk']>=0 and not meets(c,k,t):reasons.append('incomplete')
        if not reasons:continue
        item=dict(case=c,kind=k,reason=reasons)
        for actor in ['base','test']:
            q,(y,z,l,x)=entry(c,k,f,actor,world)
            assert q==r[actor]
            m=np.abs(np.diff(y[:,78:92],axis=0))
            i,j=map(int,np.unravel_index(m.argmax(),m.shape))
            item[actor]=dict(frame=i+1,axis=j,stage=l[i:i+2,:2].tolist(),step=float(m.max()),
                targets=y[i:i+2,78+j].tolist(),status=y[i:i+2,15].tolist(),result=q)
            if prefix=='blind' and ('jump' in reasons or 'lost' in reasons):
                np.savez_compressed(folder/f'{c[0]}_{actor}.npz',y=y,z=z,log=l,x=x)
        out.append(item)
    (folder/'issues.json').write_text(dump(out))
    print(prefix,Counter(k for q in out for k in q['reason']),report['all']['test'])

def service(name,src):
    jobs=[]
    for j,level in enumerate([.44,.68,.84,1.]):
        jobs.extend(tasks(8350000+2000*j,1296,level))
    batch(name+'_task',src,jobs,9)
    inspect(name,src)
if __name__=='__main__':
    src=restore()
    stage=sys.argv[1]
    name=sys.argv[2] if len(sys.argv)>2 else 'sensitivity'
    original=sys.argv[3] if len(sys.argv)>3 else 'blind'
    print(now(),stage)
    if stage=='inspect':inspect(original,src,True)
    if stage=='dense':dense(name,original,src)
    if stage=='service':service(name,src)
    print(now())
