"""Paired metrics. Keep shared failure populations and per-policy absolute counts distinct."""
from .suite import *
from collections import Counter,defaultdict
from .resume_search import meets
import csv
def quant(x):
    if not len(x):return None
    return np.percentile(np.asarray(x),[50,95,100],axis=0).round(5).tolist()
def totals(a):
    n=len(a)
    if not n:return {}
    result=dict(n=n,fall=sum(x['fall'] for x in a),pass_count=sum(x['success'] for x in a),
       hard=sum(bool(x['hard']) for x in a),hard_types=Counter(v for x in a for v in x['hard']),
       errors=Counter(v for x in a for v in x['errors']),limit=sum('limit' in x['hard'] for x in a),
       slide=sum('slide' in x['hard'] for x in a),slip_mm=quant([x['slip'] for x in a]),
       refuse=sum(x['refuse']>=0 for x in a),trigger=sum(x['trigger']>0 for x in a),
       protect=sum(x['protect']>0 for x in a),jump=max(x['jump'] for x in a),
       calm_ms=quant([20*x['calm'] for x in a if not x['fall'] and x['calm']>=0]),
       unsettled=sum(not x['fall'] and x['calm']<0 for x in a))
    if 'peaks' in a[0]:
        result.update(touch=sum(x['first_head']>=0 for x in a),forces=quant([x['peaks'] for x in a]),
           impulse=quant([x['impulses'] for x in a]),loads=quant([x['loads'] for x in a]))
    return result
def paired(a,b):
    assert len(a)==len(b)
    both=[(x,y) for x,y in zip(a,b) if x['fall'] and y['fall']]
    saved=[y for x,y in zip(a,b) if x['fall'] and not y['fall']]
    lost=[x for x,y in zip(a,b) if not x['fall'] and y['fall']]
    calm=[(20*x['calm'],20*y['calm']) for x,y in zip(a,b) if not x['fall'] and not y['fall'] and min(x['calm'],y['calm'])>=0]
    issues=Counter(k for x,y in zip(a,b) for k in set(y['hard'])-set(x['hard']))
    out=dict(n=len(a),saved=len(saved),saved_pass=sum(y['success'] for y in saved),new=len(lost),
        new_after_refusal=sum(x['refuse']>=0 for x in lost),common_falls=len(both),
        gain=sum(not x['success'] and y['success'] for x,y in zip(a,b)),
        lost_pass=sum(x['success'] and not y['success'] for x,y in zip(a,b)),
        hard_added=sum(not x['hard'] and bool(y['hard']) for x,y in zip(a,b)),added_types=issues,
        newly_changed=sum(x['hash']!=y['hash'] for x,y in zip(a,b)),before=sum(x['prefix']!=y['prefix'] for x,y in zip(a,b)),
        unnecessary=sum(y['trigger']>0 and not x['fall'] for x,y in zip(a,b)),
        calm_n=len(calm),calm_ms=quant(calm),calm_change=quant([y-x for x,y in calm]),
        positive_calm_ms=quant([(x,y) for x,y in calm if x>0]),calm_zero=sum(x==0 for x,y in calm),
        saved_calm_ms=quant([20*y['calm'] for y in saved if y['calm']>=0]),
        saved_swaps=Counter(str(min(3,y['steps'])) for y in saved),
        saved_slip=sum('slide' in y['hard'] for y in saved),
        saved_settled=sum(y['calm']>=0 for y in saved))
    if both and 'peaks' in both[0][0]:
        for k in ['peaks','impulses','loads']:
            out['both_'+k]=[quant([z[j][k] for z in both]) for j in [0,1]]
        out['both_mean']=[np.mean([z[j]['peaks'] for z in both],axis=0).round(4).tolist() for j in [0,1]]
    return out
def capacity(rows,keys):
    families=defaultdict(list)
    for c,r in rows:families[c[0]].append((c,r))
    mat=[]
    def limit(data,k):
        j=0.;broken=False;later=False
        for c,r in sorted(data,key=lambda item:item[0][-1]):
            if r[k]['fall']:broken=True
            elif not broken:j=c[-1]
            else:later=True
        return [j,int(not broken),int(later)]
    for data in families.values():
        assert len({tuple(c[:-1]) for c,r in data})==1
        mat.append([limit(data,k) for k in keys])
    x=np.array(mat)
    result={k:dict(n=len(x),mean=float(x[:,j,0].mean()),median=float(np.median(x[:,j,0])),
                    ceiling=int(x[:,j,1].sum()),nonmonotone=int(x[:,j,2].sum())) for j,k in enumerate(keys)}
    return result,x[:,:,0]
def interval(rows,keys,x):
    # Resample complete machines. Each grid block groups all levels of one throw.
    m=len(x)
    rng=np.random.default_rng(713)
    assert len(rows)%m==0 and all(len({z[0][0] for z in rows[i:i+len(rows)//m]})==1 for i in range(0,len(rows),len(rows)//m))
    losses=np.array([[r[k]['fall'] for k in keys] for c,r in rows if c[-1]],float).reshape(m,-1,len(keys)).sum(1)
    ix=rng.integers(m,size=(2500,m))
    counts=losses[ix].sum(1);energy=x[ix].mean(1)
    def ci(v):return np.percentile(v,[2.5,50,97.5]).round(4).tolist()
    return dict(fall_reduction_percent=ci(100*(1-counts[:,1]/counts[:,0])),
               threshold_gain_percent=ci(100*(energy[:,1]/energy[:,0]-1)))
def combined(name):
    if name=='combined':
        a=read('precheck');b=read('combined')
        assert [r[0] for r in a]==[r[0] for r in b]
        return [(c,dict(full_base=z['full_base'],**v)) for (c,z),(cc,v) in zip(a,b)]
    if name=='validate_mix':return read(name)
    a=read(name);b=read(name+'_rl')
    assert [r[0] for r in a]==[r[0] for r in b]
    return [(c,{**r,**s}) for (c,r),(cc,s) in zip(a,b)]
def group(rows,keys):
    col=[[r[k] for c,r in rows] for k in keys]
    return dict(absolute={k:totals(z) for k,z in zip(keys,col)},
      contrasts={keys[i]+'__'+keys[j]:paired(col[i],col[j]) for i in range(len(keys)) for j in range(i+1,len(keys))})
def output(name):
    rows=combined(name)
    dest=OUT/name
    keys=['full_base','full_test','full_execution']
    parts=defaultdict(list)
    for c,r in rows:
        parts['all'].append((c,r))
        if not c[-1]:parts['clean'].append((c,r));continue
        parts['pushed'].append((c,r))
        for k,v in zip(['task','ground','onset','direction','wave','impulse'],c[1:]):
            if k!='onset':parts[k+'_'+str(v)].append((c,r))
        parts['support_'+r['full_base']['phase']].append((c,r))
        parts['family_'+str(c[0]%4)].append((c,r))
        if r['full_base']['at']>=0 and r['full_base']['at']<c[3]:parts['early_failure'].append((c,r))
        else:parts['reached_push'].append((c,r))
        if c[2] in ('enter','exit'):
            parts['boundary_'+str(r['full_base']['cross'])].append((c,r))
    report={k:group(a,keys) for k,a in parts.items()}
    fields=['group','actor','n','fall','pass_count','hard','touch','slide','limit','unsettled','calm_p50_ms','head_p95','trunk_p95','saved_vs_parent','new_vs_parent','saved_vs_RL','new_vs_RL']
    with (dest/'scenes.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f);w.writerow(fields)
        for k,g in report.items():
            for a in keys:
                v=g['absolute'][a]
                p=g['contrasts'].get('full_base__'+a,{})
                rl=g['contrasts'].get(a+'__full_execution',{})
                w.writerow([k,a]+[v[j] for j in fields[2:10]]+[v['calm_ms'][0] if v['calm_ms'] else None,v['forces'][1][0],v['forces'][1][2],p.get('saved'),p.get('new'),rl.get('new'),rl.get('saved')])
    report['capacity'],x=capacity(rows,keys)
    report['interval']=interval(rows,keys,x)
    if 'walk_base' in rows[0][1]:
        report['walk']=group(rows,['walk_base','walk_test'])
        other=read(name+'_q09')
        assert [c for c,r in other]==[c for c,r in rows[:len(other)]]
        report['q09']=group([(c,{**a,**b}) for (c,a),(cc,b) in zip(rows,other)],keys+['full_code'])
    (dest/'summary.json').write_text(dump(report))
    exceptions=[]
    for c,r in rows:
        for mode in ['walk','full']:
            if mode+'_base' not in r:continue
            b,z=r[mode+'_base'],r[mode+'_test']
            new=sorted(set(z['hard'])-set(b['hard']))
            if new or (b['success'] and not z['success']) or (z['fall'] and not b['fall']):
                exceptions.append(dict(case=c,mode=mode,added=new,previous_pass=b['success'],new_fall=z['fall'] and not b['fall'],refused=b['refuse']))
    (dest/'exceptions.json').write_text(dump(exceptions))
    for k in ['all','pushed','clean']:
        print(k,[(u['n'],u['fall'],u['pass_count'],u['touch']) for u in report[k]['absolute'].values()])
    print(report['capacity'],report['interval'])
if __name__=='__main__':output(sys.argv[1])

