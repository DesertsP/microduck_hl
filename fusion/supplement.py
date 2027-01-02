"""Summaries for diagnostic panels, independent of the selection gate."""
from .audit import *
def extra():
    raw=load('mechanics')
    assert len(raw)==2016
    result={'mechanics':{}}
    for key in raw[0][1][0]:
        if key in ('acc_max','torque','stall'):
            result['mechanics'][key]=[np.percentile(np.array([z[key]for z in a]),95,axis=0).round(6).tolist() for a in zip(*(g for _,g in raw))]
        else:
            result['mechanics'][key]=[float(np.median([z[key]for z in a if z[key]!=None]))for a in zip(*(g for _,g in raw))]
    rows=load('long')
    falls=collections.Counter()
    tasks=collections.Counter()
    for (_,job),g in rows:
        r=g[1]
        if r['continued']!=False:continue
        tasks[job[0][1]]+=1
        if r['stable']<0:reason='rise'
        elif r['relapse']>=0:reason='repeat'
        elif r['served']<0:reason='no early progress'
        elif not r['stable_end']:reason='unstable'
        elif r['last_gain']<.4:reason='last 4 seconds'
        elif r['post_gain']<.4:reason='post'
        else:reason='other progress conditions'
        falls[reason]+=1
    result['failure']=dict(tasks=tasks,reasons=falls)
    a=np.array([g for job,g in load('revoked')])
    assert a.shape==(672,2,2,3)
    result['revoke']=a.sum(0).tolist()
    result['permits']=[]
    for tag in ('denied','fault','blocked','stop'):
        r=[g[1]for (_,c),g in rows if c[-1]==tag]
        result['permits'].append(dict(tag=tag,n=len(r),attempts=sum(t['attempt']>=0 for t in r),blocked=sum(t['blocked']>=0 for t in r)))
    z=load('permission')
    assert len(z)==2016
    for i,key in enumerate(['early','normal','late']):
        result[key]=[]
        for arm in (0,1):
            a=[v[i][arm]for _,v in z]
            f=[r for r in a if r['fall']>=0]
            u=[r for r in f if r['stable']>=0]
            result[key].append(dict(north=rate(r['north']for r in a),fall=len(f),up=len(u),
                repeat=sum(r['relapse']>=0 for r in u),head=quant([r['head_ns']for r in f]),
                seconds=quant([.02*(r['stable']-r['fall'])for r in u])))
    return result
if __name__=='__main__':
    results=extra()
    (root/'extra.json').write_text(json.dumps(results,indent=1))
    main=json.loads((base/'hashes.json').read_bytes())
    table={p.name:sha(p)for p in base.glob('*.gz')if p.name not in main}
    (base/'extra.json').write_text(json.dumps(table,indent=2))
