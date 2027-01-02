"""Interpret timing, clipping and matched movement without rescoring the gate."""
from .totals import *
from .verify import records
def onset(r):
    times=[r['at']*20,r['at5']*5]
    return min((v for v in times if v>=0),default=None)
def timing(c,r):
    t=onset(r)
    if t is None:return 'never'
    if t<c[3]*20:return 'before'
    if t>=5000:return 'brake'
    return 'moving'
def inspect():
    locked()
    out=DIR/'results';out.mkdir(exist_ok=True)
    counter={a:Counter() for a in KEYS}
    lost=Counter();weak=[];slow=[];filters=defaultdict(list)
    for i in range(6):
        for c,r in records(RESULT/('full'+str(i))):
            if c[1] not in TASKS[1:-1]:continue
            g=[r['full_'+k] for k in KEYS]
            a,b,t=g
            if not c[-1]:
                if c[5]=='hit' and b['fall']:slow.append(dict(seed=c[0],task=c[1],floor=c[2],onset=onset(b)))
                continue
            if c[-1]<=.24 and (b['fall'] or t['fall']):
                weak.append(dict(seed=c[0],task=c[1],floor=c[2],push_ms=c[3]*20,heading=c[4],wave=c[5],
                   Ns=c[-1],base_ms=onset(a),test_ms=onset(b),rl_ms=onset(t),test_phase=b['phase'],
                   test_saturated=b['sat'],test_gain=b['pre']['gain']))
            if a['success'] and not b['success']:
                lost['fell' if b['fall'] else 'refuse' if b['refuse']>=0 else 'limit_only'
                    if b['hard']==['limit'] and not b['errors'] else 'other_hard' if b['hard'] else 'tracking']+=1
            for key,u in zip(KEYS,g):
                live=not u['fall'] and u['refuse']<0
                q=counter[key]
                q[timing(c,u)]+=1
                q['limit_only']+=int(live and u['hard']==['limit'] and not u['errors'])
                q['pre_sat']+=u['sat_early']
                q['pre_total']+=min(c[3],u['span'])
                q['post_sat']+=u['sat']-u['sat_early']
                q['post_total']+=max(0,u['span']-c[3])
                q['no_issue']+=int(not u['hard'])
                q['motion_only']+=int(live and not u['errors'])
                q['later_steps']+=int(live and len(u['transitions'])>=3)
                q['confirmed_and_passed']+=int(u['success'] and u['recovery']=='resumed')
                q['ended_ready']+=int(live and u['ready'])
                q['real_pre']+=int(u['pre']['gain']>=.4)
            for name,who in [('rl',(1,2)),('three',(0,1,2))]:
                phases=[g[j]['phase'] for j in who]
                speed=[g[j]['pre']['speed'] for j in who]
                matched=max(speed)-min(speed)<= (.20 if c[1].startswith('turn') else .04)
                moving=min(g[j]['pre']['gain'] for j in who)>=.4
                support=len(set(phases))==1
                for group,include in [('moving',moving),('matched_moving',moving and matched),
                                      ('support_matched_moving',moving and matched and support)]:
                    if include:filters[name+'_'+group].append((c,[{f:v[f] for f in ['fall','success']} for v in g]))
    matched={}
    for key,u in filters.items():
        matched[key]=dict(n=len(u),rl=paired(u,2),falls=[sum(g[i]['fall'] for c,g in u) for i in range(3)])
    writecsv(out/'light-failures.csv',weak)
    result=dict(motion=counter,lost=lost,nominal=slow,matched=matched)
    (out/'timing.json').write_text(dump(result))
    print(counter,lost,slow)
    print([(k,v['n'],v['falls']) for k,v in matched.items()])
if __name__=='__main__':inspect()
