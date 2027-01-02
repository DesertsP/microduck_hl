"""Paired risk differences: resample whole machines, never individual time steps."""
from .arena import *
from collections import defaultdict
def contrast(rows,name='student',resample=4000):
    groups=defaultdict(list)
    for k,g in rows:groups[k[0]].append(g)
    result=dict(n=len(rows),machines=len(groups),actors={},pairs={})
    rng=np.random.default_rng(291286)
    ids=rng.integers(len(groups),size=(resample,len(groups)))
    for n in rows[0][1]:
        a=[g[n] for k,g in rows];b=[g[name] for k,g in rows]
        tally=Counter(v for x in a for v in x['hard'])
        losses=Counter(v for x in a for v in x['errors'])
        result['actors'][n]=dict(fall=sum(v['fall'] for v in a),done=sum(v['done'] for v in a),
            clip_frames=sum(v['clip_frames'] for v in a),clip_max=max(v['clip_max'] for v in a),
            clip_axis=np.sum([v['clip_axis'] for v in a],0).tolist(),
            pre=sum(v['fall'] and v['tick']<0 for v in a),
            after=sum(v['fall'] and v['tick']>=200 for v in a),
            back=sum(v['fall'] and (v['pitch'] or 0)<0 for v in a),
            hard=dict(tally),errors=dict(losses),audit=dict(Counter(v for x in a for v in x['audit'])),
            refuse=sum(v['refused'] for v in a),fault=sum(bool(v['hard']) for v in a),
            p99jump=round(float(np.quantile([v['jump'] for v in a],.99)),5))
        if n==name:continue
        pair=dict(saved=sum(x['fall'] and not y['fall'] for x,y in zip(a,b)),
            new=sum(y['fall'] and not x['fall'] for x,y in zip(a,b)),
            newhard=sum(not x['hard'] and bool(y['hard']) for x,y in zip(a,b)),
            lost=sum(x['done'] and not y['done'] for x,y in zip(a,b)),
            gain=sum(y['done'] and not x['done'] for x,y in zip(a,b)))
        for metric in ['fall','done']:
            m=np.array([[sum(int(v[name][metric])-int(v[n][metric]) for v in g),len(g)] for g in groups.values()])
            u=m[ids].sum(1)
            pair[metric]=np.round(np.r_[100*m[:,0].sum()/len(rows),np.percentile(100*u[:,0]/u[:,1],[2.5,97.5])],4).tolist()
        result['pairs'][n]=pair
    common=[g for k,g in rows if all(x['done'] for x in g.values())]
    result['motion']={'n':len(common)}
    for n in rows[0][1]:
        if common:result['motion'][n]={key:np.median([g[n][key] for g in common],0).round(3).tolist()
                          for key in ['joints_deg','height_mm','speed_deg']}
    return result
def routine(k):return k[3]=='base' and k[5]!='grid'
def summarize(folder=TMP):
    result={}
    for label in ['original','fir','push']:
        tag='final01'+label
        rows=read(tag,folder)
        plan=json.loads((folder/tag/'plan.json').read_bytes())
        assert plan['keys']==[k for k,g in rows]
        assert len({tuple(k) for k,g in rows})==len(rows)
        assert plan['payload']==json.loads((HERE/'balance/lock/lock.json').read_bytes())['source']
        parts={'all':rows}
        if label!='push':
            parts.update(routine=[(k,g)for k,g in rows if routine(k)],stress=[(k,g)for k,g in rows if not routine(k)])
        else:parts.update(rear=[(k,g)for k,g in rows if k[8]<0],front=[(k,g)for k,g in rows if k[8]>0])
        for part,r in parts.items():
            c=contrast(r)
            strat=defaultdict(list)
            for k,g in r:
                for key in [k[4],k[3]+':'+str(k[5]),'imu'+str(g['student']['imu']),
                            'lag'+str(g['student']['lag']),'wait'+str(k[1])]:
                    strat[key].append(g)
            c['subgroups']={key:{n:[sum(g[n]['fall'] for g in z),sum(g[n]['done'] for g in z),len(z)]
                     for n in z[0]} for key,z in strat.items()}
            result[label+'_'+part]=c
    return result
if __name__=='__main__':
    dest=HERE/'balance' if 'archive' in sys.argv else TMP
    result=summarize(dest)
    for group,c in result.items():
        print(group,c['n'],[(x['fall'],x['done']) for x in c['actors'].values()])
    if dest==TMP:
        with (dest/'final01.json').open('x') as f:json.dump(result,f,indent=1)
    else:assert result==json.loads((HERE/'final01.json').read_bytes())
